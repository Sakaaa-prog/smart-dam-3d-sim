/* =====================================================================
   Smart Dam System — simulasi 3D interaktif (Three.js + OrbitControls)
   ---------------------------------------------------------------------
   Satuan dunia: 1 unit = 1 cm.  Sumbu: x = panjang bendungan (hulu di
   kiri, hilir di kanan), y = tinggi, z = kedalaman (depan = +z).
   ===================================================================== */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

const $ = (s) => document.querySelector(s);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const lerp = (a, b, t) => a + (b - a) * t;
const rand = Math.random;

/* ---------------------------------------------------------------------
   1. GEOMETRI MODEL (cm) — alas 50 × 20 cm sesuai referensi
   --------------------------------------------------------------------- */
const F = 1.5;                                  // tebal alas
const BASE = { x0: -25, x1: 25, z0: -10, z1: 10 };
const TZ = 6;                                   // setengah kedalaman wadah
const TW = 0.3;                                 // tebal akrilik
const HULU = { x0: -23, x1: -4.6, top: 17 };
const HMAX = 13;                                // tinggi air 100 % (cm)
const TOWER = { x0: -4.6, x1: 0.4, top: 18 };
const CULV_H = 5.4;                             // tinggi saluran di bawah menara
const RAIL = { x0: 0.4, x1: 1.5 };
const GATE = { x0: 0.7, x1: 1.2, h: 7, max: 5, hw: 5.5, holeDrop: 0.9 };
const HILIR = { x0: 1.5, x1: 21, wall: 5, lip: 0.35 };   // saluran terbuka: ambang ujung rendah
const DECK = { x0: -5.6, x1: 1.5, y0: 18, y1: 18.7, hz: 7 };
const SENSOR = { x0: -18.4, x1: -14.1, trig: -17.3, echo: -15.2, face: 15.55 };
const SERVO = { hornX: 1.55, rodX: 1.93, py: 20.5, L: 2.5, R: 0 };
SERVO.R = SERVO.py - SERVO.L - (F + GATE.h - GATE.holeDrop);   // panjang batang penghubung

/* Fisika */
const g = 981;                                                          // cm/s²
const AU = (HULU.x1 - HULU.x0 - TW) * (2 * TZ - 2 * TW);                // luas muka air hulu (cm²)
const AD = (HILIR.x1 - TW - GATE.x1) * (2 * TZ - 2 * TW);               // luas muka air hilir (cm²)
const HD_MAX = HILIR.wall;                                              // tinggi hilir 100 % (cm)
// Orifis pintu: Q = Cd · b · a · √(2g·Δh).  Lebar efektif b sengaja diperkecil
// (skala waktu) — dengan lebar asli 11 cm hulu akan kosong dalam ~1 detik.
const CD = 0.61, B_EFF = 0.41;
const KG = CD * B_EFF;
const KW = 0.42 * (2 * TZ - 2 * TW) * Math.sqrt(2 * g);                 // pelimpah ambang tipis
const K_OUT = 0.6 * 1.7;                                                // celah dasar ambang ujung: Cd·A (cm²)
const FILL_RATE = 3.2;                                                  // cm/s saat isi/kuras cepat
const OPEN_RATE = 35;                                                   // laju maks bukaan pintu (%/s)

/* Kontroler otomatis */
const THR = [50, 65, 75, 85];          // ambang naik tahap (% tinggi hulu)
const STAGE_OPEN = [0, 25, 50, 75, 100];
const DB = 4;                          // deadband turun: tahap turun bila < ambang − 4 %
const DWELL_UP = 0.5;                  // kondisi naik harus bertahan (s)
const DWELL_DOWN = 1.5;                // kondisi turun harus bertahan (s)
const MIN_HOLD = 2.0;                  // jeda minimum sebelum tahap boleh turun lagi (s)
const SEV_ENTER = [50, 75], SEV_EXIT = [47, 72];   // status Siaga / Bahaya dengan histeresis
const SAMPLE = 0.1;                    // periode baca sensor (s)

/* ---------------------------------------------------------------------
   2. STATE
   --------------------------------------------------------------------- */
const S = {};
function resetState() {
  Object.assign(S, {
    hu: 0.6 * HMAX, hd: 0, fillTo: null, fillQ: 0,
    mode: 'auto', manual: 0, target: 0,
    open: 0,                     // ← SATU-SATUNYA penggerak: bukaan pintu aktual 0–100 %
    lift: 0, ang: 0,             // turunan dari `open`
    Q: 0, Qs: 0, Qout: 0,
    meas: 0.6 * HMAX, filt: 0.6 * HMAX, sev: 1, stage: 0,
    upT: 0, downT: 0, holdT: MIN_HOLD,
    ampU: 0.04, ampD: 0.03, sampleT: 0, pulseT: 0,
  });
}
resetState();
let time = 0;

/* ---------------------------------------------------------------------
   3. KINEMATIKA: SERVO → LENGAN → BATANG PENGHUBUNG → PINTU
   --------------------------------------------------------------------- */
function hornTip(deg) {           // (z, y) ujung lengan servo
  const th = deg * Math.PI / 180;
  return [-SERVO.L * Math.sin(th), SERVO.py - SERVO.L * Math.cos(th)];
}
function liftAt(deg) {
  const [tz, ty] = hornTip(deg);
  const pinY = ty - Math.sqrt(SERVO.R * SERVO.R - tz * tz);
  return pinY - (F + GATE.h - GATE.holeDrop);
}
function angleForLift(l) {
  if (l <= 0) return 0;
  if (l >= GATE.max) return 180;
  let lo = 0, hi = 180;
  for (let i = 0; i < 32; i++) { const m = (lo + hi) / 2; if (liftAt(m) < l) lo = m; else hi = m; }
  return (lo + hi) / 2;
}
/* bukaan % → tinggi celah pintu & sudut servo (serempak) */
function applyOpening(pct) {
  S.open = clamp(pct, 0, 100);
  S.lift = S.open / 100 * GATE.max;
  S.ang = angleForLift(S.lift);
}

/* debit lewat celah pintu (cm³/s, + = hulu→hilir)
   - pintu 0 %  → aliran NOL mutlak
   - penggerak  → selisih muka air hulu − hilir
   - aliran bebas (hilir di bawah celah): head = h_tinggi − a/2
   - aliran terendam (hilir menutup celah): head = |h_hulu − h_hilir|          */
function gateFlow(open, hu, hd) {
  if (open <= 0) return 0;
  const a = open / 100 * GATE.max;
  const dH = hu - hd;
  if (dH <= 1e-6) return 0;                         // hilir = saluran distribusi: tanpa aliran balik
  const hi = hu, lo = hd;
  const aE = Math.min(a, hi);                       // bagian celah yang terisi air
  if (aE <= 0) return 0;
  const head = hi - Math.max(lo, aE / 2);
  if (head <= 0) return 0;
  return KG * aE * Math.sqrt(2 * g * head);
}

/* ---------------------------------------------------------------------
   4. FISIKA
   --------------------------------------------------------------------- */
function physics(dt) {
  time += dt;

  // (3) aktuator: bukaan bergerak halus menuju target, lalu menurunkan lift & sudut
  const diff = S.target - S.open;
  const step = OPEN_RATE * dt * clamp(0.25 + Math.abs(diff) / 20, 0.25, 1);
  applyOpening(Math.abs(diff) <= step ? S.target : S.open + Math.sign(diff) * step);

  // isi / kuras cepat menuju volume pilihan (dibatasi 0–100 %)
  S.fillQ = 0;
  if (S.fillTo !== null) {
    S.fillTo = clamp(S.fillTo, 0, HMAX);
    const d = S.fillTo - S.hu, m = FILL_RATE * dt;
    const mv = Math.abs(d) <= m ? d : Math.sign(d) * m;
    S.hu = clamp(S.hu + mv, 0, HMAX);
    S.fillQ = mv / dt * AU;
    if (Math.abs(S.fillTo - S.hu) < 1e-6) S.fillTo = null;
  }

  // (1) aliran pintu berdasar selisih muka air & bukaan
  let Q = gateFlow(S.open, S.hu, S.hd);
  if (Q !== 0) {
    const eq = Math.abs(S.hu - S.hd) / (1 / AU + 1 / AD);          // volume sampai muka air sama
    const avail = S.hu * AU;                                        // volume tersedia di hulu
    Q = Math.min(Q, Math.min(eq * 0.5, avail) / dt);
  }

  // pelimpah (di atas bibir) & saluran buang dasar hilir
  const hs = S.hd - HILIR.lip;
  const Qs = hs > 0 ? Math.min(KW * Math.pow(hs, 1.5), hs * AD / dt) : 0;
  const Qout = S.hd > 1e-4 ? Math.min(K_OUT * Math.sqrt(2 * g * S.hd), S.hd * AD / dt) : 0;

  // (4) neraca volume, dibatasi ketat 0–100 %
  S.hu = clamp(S.hu - Q / AU * dt, 0, HMAX);
  S.hd = clamp(S.hd + (Q - Qs - Qout) / AD * dt, 0, HD_MAX);
  if (S.hu < 1e-5) S.hu = 0;
  if (S.hd < 0.01 && Q <= 0) S.hd = 0;            // lapisan tipis mengering bila tak ada pasokan
  S.Q = Q; S.Qs = Qs; S.Qout = Qout;

  // amplitudo riak permukaan (halus saat tenang)
  const fillF = Math.min(1, Math.abs(S.fillQ) / 600);
  const flowF = Math.min(1, Math.abs(Q) / 150);
  S.ampU = lerp(S.ampU, 0.035 + 0.12 * fillF + 0.05 * flowF, Math.min(1, dt * 2));
  S.ampD = lerp(S.ampD, 0.03 + 0.15 * flowF + 0.04 * Math.min(1, Qs / 100), Math.min(1, dt * 2));

  // sensor ultrasonik 10 Hz → kontroler
  S.sampleT += dt;
  if (S.sampleT >= SAMPLE) { S.sampleT -= SAMPLE; sampleSensor(); }
  S.pulseT += dt;
  if (S.pulseT >= 0.5) { S.pulseT = 0; emitPulse(); }
}

/* (2) pembacaan sensor + kontroler otomatis dengan histeresis, deadband & dwell */
function sampleSensor() {
  S.meas = clamp(S.hu + (rand() - 0.5) * 0.06, 0, HMAX);       // HC-SR04 + derau
  S.filt += 0.35 * (S.meas - S.filt);                             // filter EMA (redam riak/derau)
  const pct = S.filt / HMAX * 100;

  // status Normal / Siaga / Bahaya — masuk & keluar pada ambang berbeda
  if (S.sev < 2 && pct >= SEV_ENTER[1]) S.sev = 2;
  else if (S.sev === 2 && pct < SEV_EXIT[1]) S.sev = pct >= SEV_ENTER[0] ? 1 : (pct >= SEV_EXIT[0] ? 1 : 0);
  else if (S.sev === 0 && pct >= SEV_ENTER[0]) S.sev = 1;
  else if (S.sev === 1 && pct < SEV_EXIT[0]) S.sev = 0;

  // tahap pintu: naik cepat (dwell pendek), turun lambat (deadband + dwell + jeda)
  S.holdT += SAMPLE;
  const wantUp = S.stage < 4 && pct >= THR[S.stage];
  const wantDown = S.stage > 0 && pct < THR[S.stage - 1] - DB;
  S.upT = wantUp ? S.upT + SAMPLE : 0;
  S.downT = wantDown ? S.downT + SAMPLE : 0;
  if (S.upT >= DWELL_UP - 1e-9) { S.stage++; S.upT = 0; S.downT = 0; S.holdT = 0; }
  else if (S.downT >= DWELL_DOWN - 1e-9 && S.holdT >= MIN_HOLD) { S.stage--; S.downT = 0; S.holdT = 0; }

  S.target = S.mode === 'auto' ? STAGE_OPEN[S.stage] : S.manual;
}

/* ---------------------------------------------------------------------
   5. RENDERER, SCENE, KAMERA, CAHAYA
   --------------------------------------------------------------------- */
const canvas = $('#scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.NeutralToneMapping;     // putih tetap putih, warna tidak pudar
renderer.toneMappingExposure = 1.0;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0d1117);
scene.fog = new THREE.Fog(0x0d1117, 150, 340);

const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.85;

const camera = new THREE.PerspectiveCamera(34, window.innerWidth / window.innerHeight, 0.5, 600);
const CAM_HOME = { pos: new THREE.Vector3(30, 31, 64), target: new THREE.Vector3(0, 2.5, 0) };
camera.position.copy(CAM_HOME.pos);

const controls = new OrbitControls(camera, canvas);
controls.target.copy(CAM_HOME.target);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 14;
controls.maxDistance = 160;
controls.minPolarAngle = 0;
controls.maxPolarAngle = Math.PI;        // bebas sampai ke bawah alas
controls.screenSpacePanning = true;
controls.update();

scene.add(new THREE.HemisphereLight(0xe9f0ff, 0x1b2129, 0.55));     // ambient seimbang
const sun = new THREE.DirectionalLight(0xfff2e2, 2.3);                 // key light hangat
sun.position.set(24, 44, 30);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -32, right: 32, top: 22, bottom: -22, near: 5, far: 120 });
sun.shadow.bias = -0.0003;
sun.shadow.normalBias = 0.02;
sun.shadow.radius = 4;
scene.add(sun);
const fill = new THREE.DirectionalLight(0xdbe7ff, 0.45);               // fill lembut sisi kiri-depan
fill.position.set(-34, 18, 28);
scene.add(fill);
const rimCool = new THREE.DirectionalLight(0xa9cdff, 1.5);             // rim dingin dari belakang-kiri
rimCool.position.set(-18, 26, -42);
scene.add(rimCool);
const rimWarm = new THREE.DirectionalLight(0xffd6b0, 0.7);             // rim hangat rendah belakang-kanan
rimWarm.position.set(36, 10, -30);
scene.add(rimWarm);

// lantai gelap + pendar lembut di bawah bendungan
const floor = new THREE.Mesh(
  new THREE.CircleGeometry(260, 64),
  new THREE.ShadowMaterial({ color: 0x000000, opacity: 0.55 }),   // hanya bayangan → latar tetap gelap pekat
);
floor.rotation.x = -Math.PI / 2;
floor.position.y = -0.02;
floor.receiveShadow = true;
scene.add(floor);
{
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const x = c.getContext('2d');
  const gr = x.createRadialGradient(128, 128, 0, 128, 128, 128);
  gr.addColorStop(0, 'rgba(110,140,185,0.16)'); gr.addColorStop(0.6, 'rgba(60,85,120,0.06)'); gr.addColorStop(1, 'rgba(40,55,80,0)');
  x.fillStyle = gr; x.fillRect(0, 0, 256, 256);
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
  const glow = new THREE.Mesh(new THREE.PlaneGeometry(90, 48), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false }));
  glow.rotation.x = -Math.PI / 2; glow.position.y = -0.005; glow.material.fog = false;
  scene.add(glow);
}

/* ---------------------------------------------------------------------
   6. TEKSTUR PROSEDURAL & MATERIAL
   --------------------------------------------------------------------- */
/* noise halus yang bisa diulang (tileable) — tekstur satin akrilik putih */
function satinNoiseTex(size = 256) {
  const c = document.createElement('canvas'); c.width = c.height = size;
  const x = c.getContext('2d'), img = x.createImageData(size, size);
  const grid = (n) => { const g = new Float32Array(n * n); for (let i = 0; i < g.length; i++) g[i] = rand(); return g; };
  const oct = [[16, 0.55, grid(16)], [32, 0.3, grid(32)], [64, 0.15, grid(64)]];
  const smp = (g, n, u, v) => {
    const fx = u * n, fy = v * n, x0 = Math.floor(fx), y0 = Math.floor(fy), tx = fx - x0, ty = fy - y0;
    const at = (i, j) => g[((j % n + n) % n) * n + ((i % n + n) % n)];
    const sx = tx * tx * (3 - 2 * tx), sy = ty * ty * (3 - 2 * ty);
    return lerp(lerp(at(x0, y0), at(x0 + 1, y0), sx), lerp(at(x0, y0 + 1), at(x0 + 1, y0 + 1), sx), sy);
  };
  for (let j = 0; j < size; j++) for (let i = 0; i < size; i++) {
    let v = 0; for (const [n, a, gr] of oct) v += a * smp(gr, n, i / size, j / size);
    const k = (j * size + i) * 4, g8 = Math.round(205 + v * 50);
    img.data[k] = img.data[k + 1] = img.data[k + 2] = g8; img.data[k + 3] = 255;
  }
  x.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(3, 3);
  return t;
}
/* normal map riak air (tileable, frekuensi bulat) */
function waterNormalTex(size = 256) {
  const hgt = new Float32Array(size * size);
  const W = [[1, 2, 1.0], [3, -1, 0.6], [-2, 4, 0.4], [5, 3, 0.25], [-6, 5, 0.18], [8, -7, 0.1], [11, 4, 0.07]].map((w) => [...w, rand() * 6.283]);
  for (let j = 0; j < size; j++) for (let i = 0; i < size; i++) {
    let v = 0; for (const [kx, ky, a, ph] of W) v += a * Math.sin(6.2832 * (kx * i + ky * j) / size + ph);
    hgt[j * size + i] = v;
  }
  const c = document.createElement('canvas'); c.width = c.height = size;
  const x = c.getContext('2d'), img = x.createImageData(size, size);
  const H = (i, j) => hgt[((j + size) % size) * size + ((i + size) % size)];
  for (let j = 0; j < size; j++) for (let i = 0; i < size; i++) {
    const dx = (H(i + 1, j) - H(i - 1, j)) * 0.9, dy = (H(i, j + 1) - H(i, j - 1)) * 0.9;
    const l = Math.hypot(dx, dy, 1), k = (j * size + i) * 4;
    img.data[k] = (-dx / l * 0.5 + 0.5) * 255; img.data[k + 1] = (-dy / l * 0.5 + 0.5) * 255;
    img.data[k + 2] = (1 / l * 0.5 + 0.5) * 255; img.data[k + 3] = 255;
  }
  x.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(3, 2);
  return t;
}
/* buih halus (alpha) untuk semburan / tirai */
function foamTex() {
  const c = document.createElement('canvas'); c.width = 512; c.height = 128;
  const x = c.getContext('2d');
  x.fillStyle = '#000'; x.fillRect(0, 0, 512, 128);
  x.filter = 'blur(1.6px)';
  for (let i = 0; i < 170; i++) {
    const y = rand() * 128, x0 = rand() * 512, l = 18 + rand() * 90, a = 0.15 + rand() * 0.55;
    x.strokeStyle = `rgba(255,255,255,${a})`; x.lineWidth = 0.8 + rand() * 2.2; x.lineCap = 'round';
    for (const off of [0, -512]) { x.beginPath(); x.moveTo(x0 + off, y); x.quadraticCurveTo(x0 + off + l / 2, y + (rand() - 0.5) * 6, x0 + off + l, y); x.stroke(); }
  }
  x.filter = 'none';
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}
const SATIN = satinNoiseTex();
const WATER_N = waterNormalTex();
const FOAM = foamTex();

const M = {
  // akrilik putih susu: satin, sedikit sheen, tekstur halus
  milk: new THREE.MeshPhysicalMaterial({
    color: 0xf4f5f7, roughness: 0.44, metalness: 0, roughnessMap: SATIN, bumpMap: SATIN, bumpScale: 0.35,
    clearcoat: 0.12, clearcoatRoughness: 0.45, sheen: 0.25, sheenRoughness: 0.8, sheenColor: 0xffffff,
  }),
  // akrilik bening: muka lebar hampir tak terlihat, specular & clearcoat tipis
  glass: new THREE.MeshPhysicalMaterial({
    color: 0xf2f9ff, roughness: 0.02, metalness: 0, transparent: true, opacity: 0.075, ior: 1.49,
    specularIntensity: 1, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.5, side: THREE.DoubleSide, depthWrite: false,
  }),
  // sisi potongan akrilik (tebal 3 mm) — memantulkan cahaya lebih terang
  glassCut: new THREE.MeshPhysicalMaterial({
    color: 0xd9eefc, roughness: 0.12, metalness: 0, transparent: true, opacity: 0.55, ior: 1.49,
    clearcoat: 1, clearcoatRoughness: 0.05, envMapIntensity: 1.8, depthWrite: false,
  }),
  edge: new THREE.LineBasicMaterial({ color: 0xcfe8ff, transparent: true, opacity: 0.35 }),
  water: new THREE.MeshPhysicalMaterial({
    color: 0x2a8cff, emissive: 0x08356f, emissiveIntensity: 0.35, roughness: 0.05, metalness: 0,
    transparent: true, opacity: 0.8, ior: 1.33, specularIntensity: 1, clearcoat: 1, clearcoatRoughness: 0.03,
    normalMap: WATER_N, normalScale: new THREE.Vector2(0.35, 0.35), envMapIntensity: 1.0, depthWrite: false,
  }),
  // pintu geser: akrilik bening bernuansa biru (seperti referensi)
  gate: new THREE.MeshPhysicalMaterial({
    color: 0xb8d8f6, roughness: 0.04, transparent: true, opacity: 0.3, ior: 1.49,
    clearcoat: 1, clearcoatRoughness: 0.03, envMapIntensity: 1.5, depthWrite: false, side: THREE.DoubleSide,
  }),
  gateCut: new THREE.MeshPhysicalMaterial({
    color: 0x8fc0ec, roughness: 0.12, transparent: true, opacity: 0.8, clearcoat: 1, envMapIntensity: 1.6, depthWrite: false,
  }),
  // plastik biru semi-gloss SG90
  servo: new THREE.MeshPhysicalMaterial({ color: 0x2457d4, roughness: 0.3, metalness: 0, clearcoat: 0.6, clearcoatRoughness: 0.18 }),
  pcb: new THREE.MeshPhysicalMaterial({ color: 0x1c58b5, roughness: 0.55, clearcoat: 0.35, clearcoatRoughness: 0.3 }),
  metal: new THREE.MeshStandardMaterial({ color: 0xd3d8de, roughness: 0.3, metalness: 1 }),
  brushed: new THREE.MeshStandardMaterial({ color: 0xc9cfd6, roughness: 0.42, metalness: 1, roughnessMap: SATIN }),
  screw: new THREE.MeshStandardMaterial({ color: 0xaab2bc, roughness: 0.35, metalness: 1 }),
  dark: new THREE.MeshStandardMaterial({ color: 0x2c323b, roughness: 0.8 }),
  chip: new THREE.MeshStandardMaterial({ color: 0x15181d, roughness: 0.6 }),
  trough: new THREE.MeshStandardMaterial({ color: 0x9aa7b6, roughness: 0.8 }),
};

/* ---------------------------------------------------------------------
   7. PEMBANGUN BENTUK
   --------------------------------------------------------------------- */
function place(mesh, x0, x1, y0, y1, z0, z1) {
  mesh.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
  scene.add(mesh);
  return mesh;
}
function milkBox(x0, x1, y0, y1, z0, z1, r = 0.12) {
  const w = x1 - x0, h = y1 - y0, d = z1 - z0;
  const rad = Math.min(r, w / 2.01, h / 2.01, d / 2.01);
  const m = new THREE.Mesh(new RoundedBoxGeometry(w, h, d, 3, rad), M.milk);
  m.castShadow = true; m.receiveShadow = true;
  return place(m, x0, x1, y0, y1, z0, z1);
}
function rbox(x0, x1, y0, y1, z0, z1, mat, r = 0.1) {
  const w = x1 - x0, h = y1 - y0, d = z1 - z0;
  const m = new THREE.Mesh(new RoundedBoxGeometry(w, h, d, 3, Math.min(r, w / 2.01, h / 2.01, d / 2.01)), mat);
  m.castShadow = true; m.receiveShadow = true;
  return place(m, x0, x1, y0, y1, z0, z1);
}
function box(x0, x1, y0, y1, z0, z1, mat) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), mat);
  return place(m, x0, x1, y0, y1, z0, z1);
}
const edgeMats = [];
function glass(x0, x1, y0, y1, z0, z1, edgeMat = M.edge) {
  // muka lebar = akrilik bening, 4 sisi tipis = potongan akrilik yang berkilau
  const dims = [x1 - x0, y1 - y0, z1 - z0], thin = dims.indexOf(Math.min(...dims));
  const mats = [0, 1, 2, 3, 4, 5].map((i) => (Math.floor(i / 2) === thin ? M.glass : M.glassCut));
  const m = box(x0, x1, y0, y1, z0, z1, mats);
  m.renderOrder = 3;
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry), edgeMat);
  e.renderOrder = 4;
  m.add(e);
  return m;
}
function canvasTex(w, h, draw) {
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

/* ---------------------------------------------------------------------
   8. MEMBANGUN BENDUNGAN
   --------------------------------------------------------------------- */
// alas putih susu 50 × 20 cm
milkBox(BASE.x0, BASE.x1, 0, F, BASE.z0, BASE.z1, 0.3);

// bayangan kontak (ambient occlusion palsu) di sambungan kepingan pada alas
{
  const PX = 20, c = document.createElement('canvas'); c.width = 50 * PX; c.height = 20 * PX;
  const x = c.getContext('2d');
  const X = (v) => (v + 25) * PX, Z = (v) => (v + 10) * PX;
  x.fillStyle = '#000'; x.fillRect(0, 0, c.width, c.height);
  x.filter = 'blur(7px)'; x.fillStyle = '#fff'; x.strokeStyle = '#fff';
  x.globalAlpha = 0.95; x.fillRect(X(-4.9), Z(-6.3), 5.6 * PX, 12.6 * PX);               // menara
  x.fillRect(X(0.2), Z(-6.5), 1.5 * PX, 1.4 * PX); x.fillRect(X(0.2), Z(5.1), 1.5 * PX, 1.4 * PX); // rel
  x.globalAlpha = 0.6; x.lineWidth = 0.7 * PX;
  x.strokeRect(X(-23), Z(-6), 18.4 * PX, 12 * PX);                                          // dinding hulu
  x.beginPath(); x.moveTo(X(1.5), Z(-6)); x.lineTo(X(21), Z(-6)); x.moveTo(X(1.5), Z(6)); x.lineTo(X(21), Z(6)); x.stroke();
  x.globalAlpha = 0.8; x.fillRect(X(-21.8), Z(-9.8), 2.6 * PX, 2.6 * PX);                  // dudukan pipa
  x.globalAlpha = 0.45; x.lineWidth = 0.4 * PX; x.strokeRect(X(21.6), Z(-5.2), 2.8 * PX, 10.4 * PX);
  const tex = new THREE.CanvasTexture(c);
  const ao = new THREE.Mesh(new THREE.PlaneGeometry(50, 20), new THREE.MeshBasicMaterial({
    color: 0x000000, alphaMap: tex, transparent: true, opacity: 0.3, depthWrite: false,
    polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
  }));
  ao.rotation.x = -Math.PI / 2; ao.position.set(0, F + 0.003, 0);
  scene.add(ao);
}

// --- wadah hulu (akrilik bening) ---
const huluEdge = M.edge.clone();
glass(HULU.x0, HULU.x0 + TW, F, HULU.top, -TZ, TZ, huluEdge);                // kiri
glass(HULU.x0 + TW, HULU.x1, F, HULU.top, TZ - TW, TZ, huluEdge);            // depan
glass(HULU.x0 + TW, HULU.x1, F, HULU.top, -TZ, -TZ + TW, huluEdge);          // belakang
glass(HULU.x1 - TW, HULU.x1, F + CULV_H + 0.15, HULU.top, -TZ + TW, TZ - TW, huluEdge); // kanan (di atas saluran)

// skala ketinggian (penggaris) di sisi dalam dinding depan
{
  const tex = canvasTex(128, 1024, (c, w, h) => {
    c.fillStyle = 'rgba(255,255,255,0.92)'; c.fillRect(0, 0, w, h);
    c.strokeStyle = '#9aa6b5'; c.lineWidth = 2; c.strokeRect(1, 1, w - 2, h - 2);
    const pxPerCm = h / 15;
    c.font = '600 30px Inter, Segoe UI, Arial'; c.textAlign = 'right'; c.textBaseline = 'middle';
    for (let mm = 0; mm <= 150; mm++) {
      const y = h - mm / 10 * pxPerCm;
      const cm = mm % 10 === 0, half = mm % 5 === 0;
      c.strokeStyle = '#3d4756'; c.lineWidth = cm ? 3 : 1.4;
      c.beginPath(); c.moveTo(0, y); c.lineTo(cm ? 50 : half ? 34 : 20, y); c.stroke();
      if (cm && mm > 0 && mm < 150) { c.fillStyle = '#2b3542'; c.fillText(String(mm / 10), w - 10, y); }
    }
    for (const [pct, col] of [[50, '#d98e04'], [75, '#e0443f']]) {
      const y = h - (HMAX * pct / 100) * pxPerCm;
      c.fillStyle = col; c.fillRect(0, y - 4, w, 8);
    }
  });
  const ruler = new THREE.Mesh(new THREE.PlaneGeometry(1.3, 15), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.6, transparent: true }));
  ruler.position.set(HULU.x1 - 1.3, F + 7.5, TZ - TW - 0.02);
  ruler.renderOrder = 2;
  scene.add(ruler);
}
// garis ambang siaga / bahaya
for (const [pct, col, txt] of [[50, 0xd98e04, 'SIAGA 50%'], [75, 0xe0443f, 'BAHAYA 75%']]) {
  const y = F + HMAX * pct / 100;
  const ln = box(HULU.x0 + TW + 0.2, HULU.x1 - 2.1, y - 0.03, y + 0.03, TZ - TW - 0.03, TZ - TW - 0.01,
    new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.7 }));
  ln.renderOrder = 2;
  const tex = canvasTex(256, 48, (c, w, h) => {
    c.font = '700 30px Inter, Segoe UI, Arial'; c.fillStyle = '#' + col.toString(16).padStart(6, '0');
    c.textBaseline = 'middle'; c.fillText(txt, 4, h / 2);
  });
  const lab = new THREE.Mesh(new THREE.PlaneGeometry(3.4, 0.64), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false }));
  lab.position.set(HULU.x0 + 2.2, y + 0.45, TZ - TW - 0.02);
  lab.renderOrder = 2;
  scene.add(lab);
}

// --- menara gerbang putih susu (dengan saluran di bawahnya) ---
milkBox(TOWER.x0, TOWER.x1, F + CULV_H, TOWER.top, -TZ, TZ);               // blok atas
milkBox(TOWER.x0, TOWER.x1, F, F + CULV_H + 0.1, TZ - 0.6, TZ);            // pilar depan
milkBox(TOWER.x0, TOWER.x1, F, F + CULV_H + 0.1, -TZ, -TZ + 0.6);          // pilar belakang

// --- rel pintu (kanal U di kedua sisi) ---
for (const s of [1, -1]) {
  const zOut = s * 6.3, zIn = s * 5.3;
  const [za, zb] = s > 0 ? [zIn, zOut] : [zOut, zIn];
  milkBox(RAIL.x0, GATE.x0 - 0.02, F, TOWER.top, za, zb, 0.05);
  milkBox(GATE.x1 + 0.02, RAIL.x1, F, TOWER.top, za, zb, 0.05);
  const [zc, zd] = s > 0 ? [5.75, zOut] : [zOut, -5.75];
  milkBox(GATE.x0 - 0.02, GATE.x1 + 0.02, F, TOWER.top, zc, zd, 0.05);
}

// --- jembatan atas ---
milkBox(DECK.x0, DECK.x1, DECK.y0, DECK.y1, -DECK.hz, DECK.hz, 0.15);

// --- pintu geser (akrilik biru) dengan lubang kait ---
const gateMesh = (() => {
  const sh = new THREE.Shape();
  sh.moveTo(-GATE.hw, 0); sh.lineTo(GATE.hw, 0); sh.lineTo(GATE.hw, GATE.h); sh.lineTo(-GATE.hw, GATE.h); sh.closePath();
  const hole = new THREE.Path(); hole.absarc(0, GATE.h - GATE.holeDrop, 0.32, 0, Math.PI * 2, true);
  sh.holes.push(hole);
  const slot = new THREE.Path();                       // lubang kait kedua (bentuk slot)
  slot.moveTo(-2.6, GATE.h - 1.2); slot.lineTo(-1.6, GATE.h - 1.2); slot.lineTo(-1.6, GATE.h - 0.6); slot.lineTo(-2.6, GATE.h - 0.6); slot.closePath();
  const slot2 = new THREE.Path();
  slot2.moveTo(1.6, GATE.h - 1.2); slot2.lineTo(2.6, GATE.h - 1.2); slot2.lineTo(2.6, GATE.h - 0.6); slot2.lineTo(1.6, GATE.h - 0.6); slot2.closePath();
  sh.holes.push(slot, slot2);
  const geo = new THREE.ExtrudeGeometry(sh, { depth: GATE.x1 - GATE.x0, bevelEnabled: false, curveSegments: 24 });
  const m = new THREE.Mesh(geo, [M.gate, M.gateCut]);        // grup 0 = muka, 1 = sisi potongan
  m.rotation.y = Math.PI / 2;                          // ekstrusi lokal z → sumbu x dunia
  m.position.set(GATE.x0, F, 0);
  m.renderOrder = 2;
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30), new THREE.LineBasicMaterial({ color: 0x5c9ee0, transparent: true, opacity: 0.45 }));
  m.add(e);
  scene.add(m);
  return m;
})();
// pin kait yang menembus lubang pintu
const gatePin = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.2, SERVO.rodX - GATE.x0 + 0.35, 20), M.metal);
gatePin.rotation.z = Math.PI / 2;
scene.add(gatePin);

// --- wadah hilir (akrilik bening, lebih rendah) ---
glass(HILIR.x0, HILIR.x1, F, F + HILIR.wall, TZ - TW, TZ);
glass(HILIR.x0, HILIR.x1, F, F + HILIR.wall, -TZ, -TZ + TW);
glass(HILIR.x1 - TW, HILIR.x1, F + 0.12, F + HILIR.lip, -TZ + TW, TZ - TW);  // ambang ujung rendah (celah dasar di bawahnya)
// bak penampung luapan di alas
const trough = box(21.6, 24.4, F - 0.35, F + 0.02, -5.2, 5.2, M.trough);
trough.receiveShadow = true;
const troughWater = box(21.7, 24.3, F - 0.3, F + 0.03, -5.1, 5.1,
  new THREE.MeshPhysicalMaterial({ color: 0x3f98e8, transparent: true, opacity: 0, roughness: 0.05, depthWrite: false }));
troughWater.renderOrder = 1;

// --- sensor ultrasonik HC-SR04 (menghadap ke bawah) ---
milkBox(SENSOR.x0 + 0.1, SENSOR.x1 - 0.1, HULU.top, HULU.top + 0.5, -TZ - 0.5, TZ + 0.5, 0.08);   // balok melintang
rbox(SENSOR.x0, SENSOR.x1, 16.75, HULU.top, -1.05, 1.05, M.pcb, 0.05);
rbox(-16.7, -15.8, 16.48, 16.75, -0.2, 0.3, M.metal, 0.1);                                      // kristal osilator
rbox(-16.55, -15.95, 16.6, 16.75, -0.85, -0.45, M.chip, 0.03);                                  // IC kecil
const grillTex = canvasTex(128, 128, (c, w) => {
  c.fillStyle = '#2a2f36'; c.fillRect(0, 0, w, w);
  c.fillStyle = '#4a515b';
  for (let j = 0; j < 16; j++) for (let i = 0; i < 16; i++) { c.beginPath(); c.arc(i * 8 + 4 + (j % 2) * 4, j * 8 + 4, 2.2, 0, 6.283); c.fill(); }
});
const grillMat = new THREE.MeshStandardMaterial({ map: grillTex, roughness: 0.6, metalness: 0.4 });
for (const cx of [SENSOR.trig, SENSOR.echo]) {
  const hgt = 16.75 - SENSOR.face;
  const cyl = new THREE.Mesh(new THREE.CylinderGeometry(0.8, 0.8, hgt, 40, 1, true), M.brushed);
  cyl.position.set(cx, (16.75 + SENSOR.face) / 2, 0); cyl.castShadow = true;
  scene.add(cyl);
  const rimRing = new THREE.Mesh(new THREE.TorusGeometry(0.76, 0.05, 10, 40), M.metal);
  rimRing.rotation.x = Math.PI / 2; rimRing.position.set(cx, SENSOR.face + 0.02, 0);
  scene.add(rimRing);
  const mesh = new THREE.Mesh(new THREE.CircleGeometry(0.74, 40), grillMat);
  mesh.rotation.x = Math.PI / 2;
  mesh.position.set(cx, SENSOR.face + 0.05, 0);
  scene.add(mesh);
}
{ // label HC-SR04 di tepi PCB
  const tex = canvasTex(256, 40, (c, w, h) => {
    c.fillStyle = '#1f5fbf'; c.fillRect(0, 0, w, h);
    c.font = '700 26px Inter, Segoe UI, Arial'; c.fillStyle = '#ffffff'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.fillText('HC-SR04', w / 2, h / 2 + 1);
  });
  const lab = new THREE.Mesh(new THREE.PlaneGeometry(SENSOR.x1 - SENSOR.x0, 0.25), new THREE.MeshBasicMaterial({ map: tex }));
  lab.position.set((SENSOR.x0 + SENSOR.x1) / 2, 16.875, 1.06);
  scene.add(lab);
}

// --- servo SG90 di atas jembatan ---
milkBox(-1.3, 1.45, DECK.y1, 19.9, -1.1, 2.0, 0.08);                 // dudukan
{
  rbox(-0.9, 1.4, 19.9, 21.1, -0.6, 1.65, M.servo, 0.12);              // bodi plastik
  rbox(0.5, 0.72, 20.05, 20.95, -1.15, 2.2, M.servo, 0.06);             // telinga dudukan
  for (const zz of [-0.9, 1.95]) {                                      // baut dudukan
    const sc = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.13, 0.12, 16), M.screw);
    sc.rotation.z = Math.PI / 2; sc.position.set(0.78, 20.5, zz); scene.add(sc);
  }
  const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.58, 0.6, 0.16, 32), M.servo);
  cap.rotation.z = Math.PI / 2; cap.position.set(1.48, SERVO.py, 0); scene.add(cap);
  const boss = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.3, 0.12, 20), M.servo);
  boss.rotation.z = Math.PI / 2; boss.position.set(1.42, SERVO.py, 1.0); scene.add(boss);
  const tex = canvasTex(256, 128, (c, w, h) => {
    c.fillStyle = '#161a22'; c.fillRect(0, 0, w, h);
    c.fillStyle = '#e1b84f'; c.font = '800 58px Inter, Segoe UI, Arial'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.fillText('SG90', w / 2, h * 0.42);
    c.font = '600 20px Inter, Segoe UI, Arial'; c.fillText('MICRO SERVO 9g', w / 2, h * 0.78);
  });
  const st = new THREE.Mesh(new THREE.PlaneGeometry(1.12, 0.56), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.4 }));
  st.position.set(-0.18, 20.5, 1.66); scene.add(st);
}
// lengan servo (horn) putih — berputar pada bidang y-z
const hornPivot = new THREE.Group();
{
  const outer = new THREE.Group();
  outer.position.set(SERVO.hornX, SERVO.py, 0);
  outer.rotation.y = Math.PI / 2;                    // lokal z → x dunia
  scene.add(outer);
  outer.add(hornPivot);
  const L = SERVO.L, r1 = 0.33, rs = 0.42, s = 0.85;
  const sh = new THREE.Shape();
  sh.moveTo(-rs, s); sh.lineTo(-r1, -L);
  sh.absarc(0, -L, r1, Math.PI, Math.PI * 2, false);
  sh.lineTo(rs, s);
  sh.absarc(0, s, rs, 0, Math.PI, false);
  for (const hy of [-0.9, -1.6]) { const h = new THREE.Path(); h.absarc(0, hy, 0.11, 0, Math.PI * 2, true); sh.holes.push(h); }
  const arm = new THREE.Mesh(new THREE.ExtrudeGeometry(sh, { depth: 0.22, bevelEnabled: true, bevelSize: 0.03, bevelThickness: 0.03, bevelSegments: 2, curveSegments: 20 }), M.milk);
  arm.castShadow = true;
  hornPivot.add(arm);
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.62, 0.62, 0.32, 28), M.milk);
  hub.rotation.x = Math.PI / 2; hub.position.z = 0.1; hornPivot.add(hub);
  const screw = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.2, 0.4, 16), M.screw);
  screw.rotation.x = Math.PI / 2; screw.position.z = 0.15; hornPivot.add(screw);
}
// batang penghubung vertikal
const rod = new THREE.Mesh(new RoundedBoxGeometry(0.24, 1, 0.55, 2, 0.08), M.milk);
rod.castShadow = true;
scene.add(rod);
const tipPin = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.13, 0.7, 14), M.metal);
tipPin.rotation.z = Math.PI / 2;
scene.add(tipPin);

/* ---------------------------------------------------------------------
   9. AIR (badan air dengan permukaan bergelombang)
   --------------------------------------------------------------------- */
function wave(x, z, t, amp) {
  return amp * (Math.sin(x * 0.8 + t * 1.9 + z * 0.3) * 0.5 +
                Math.sin(x * 1.7 - t * 2.6 + z * 0.9) * 0.3 +
                Math.sin(z * 1.3 + t * 2.2 - x * 0.4) * 0.2);
}
function makeWater(x0, x1, z0, z1, nx, nz) {
  const geo = new THREE.BoxGeometry(x1 - x0, 1, z1 - z0, nx, 1, nz);
  geo.translate(0, 0.5, 0);
  geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(geo.attributes.position.count * 3).fill(1), 3));
  const mat = M.water.clone();
  mat.vertexColors = true;
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set((x0 + x1) / 2, F, (z0 + z1) / 2);
  mesh.renderOrder = 1;
  mesh.frustumCulled = false;
  mesh.userData.base = Float32Array.from(geo.attributes.position.array);
  scene.add(mesh);
  return mesh;
}
function updateWater(mesh, level, ampFn, seed, levelFn = null) {
  if (level < 0.015) { mesh.visible = false; return; }
  mesh.visible = true;
  const base = mesh.userData.base, a = mesh.geometry.attributes.position.array;
  const ox = mesh.position.x, oz = mesh.position.z;
  for (let i = 0; i < a.length; i += 3) {
    if (base[i + 1] > 0.5) {
      const x = base[i] + ox, z = base[i + 2] + oz;
      const lv = levelFn ? levelFn(x) : level;
      const amp = Math.min(ampFn(x), lv * 0.3);
      a[i + 1] = Math.max(0.005, lv + wave(x, z, time + seed, amp));
    } else a[i + 1] = 0;
  }
  // gradasi biru: dasar lebih pekat pada air dalam, air dangkal lebih jernih
  const col = mesh.geometry.attributes.color.array;
  const deep = 1 - 0.5 * clamp(level / 12, 0, 1);
  for (let i = 0; i < a.length; i += 3) {
    const t = clamp(a[i + 1] / Math.max(level, 1e-3), 0, 1);
    const b = lerp(deep, 1, t * t);
    col[i] = b * 0.86; col[i + 1] = b * 0.95; col[i + 2] = b;
  }
  mesh.geometry.attributes.color.needsUpdate = true;
  mesh.material.opacity = lerp(0.5, 0.86, clamp(level / 9, 0, 1));
  mesh.geometry.attributes.position.needsUpdate = true;
  mesh.geometry.computeVertexNormals();
}
const wHulu = makeWater(HULU.x0 + TW, HULU.x1, -TZ + TW, TZ - TW, 54, 24);
const wCulv = makeWater(TOWER.x0, GATE.x0, -5.3, 5.3, 8, 10);
const wGap = makeWater(GATE.x0 + 0.01, GATE.x1, -5.3, 5.3, 1, 1);
const wHilir = makeWater(GATE.x1, HILIR.x1 - TW, -TZ + TW, TZ - TW, 54, 24);

// tekstur garis arus untuk semburan & tirai pelimpah
const streakTex = canvasTex(256, 64, (c, w, h) => {
  const gr = c.createLinearGradient(0, 0, w, 0);
  gr.addColorStop(0, 'rgba(70,150,240,0.78)'); gr.addColorStop(1, 'rgba(90,165,245,0.6)');
  c.fillStyle = gr; c.fillRect(0, 0, w, h);
  for (let i = 0; i < 60; i++) {
    c.strokeStyle = `rgba(235,246,255,${0.15 + rand() * 0.4})`; c.lineWidth = 0.8 + rand() * 1.6;
    const y = rand() * h, x = rand() * w, l = 20 + rand() * 70;
    c.beginPath(); c.moveTo(x, y); c.lineTo(x + l, y); c.stroke();
  }
});
streakTex.wrapS = streakTex.wrapT = THREE.RepeatWrapping;

// semburan dari celah bawah pintu: profilnya DIGABUNG ke muka air hilir (satu badan air,
// tanpa tepi ganda). Di atasnya hanya lapisan buih halus yang ikut bergerak.
const JET_NX = 40, JET_NZ = 10;
const foamGeo = new THREE.PlaneGeometry(1, 1, JET_NX, JET_NZ);
foamGeo.rotateX(-Math.PI / 2); foamGeo.translate(0.5, 0, 0);          // x: 0..1, z: −0.5..0.5
const foamBase = Float32Array.from(foamGeo.attributes.position.array);
const foamMap = FOAM.clone(); foamMap.needsUpdate = true; foamMap.wrapS = foamMap.wrapT = THREE.RepeatWrapping; foamMap.repeat.set(1.5, 2);
const foamMat = new THREE.MeshStandardMaterial({
  color: 0xffffff, alphaMap: foamMap, transparent: true, opacity: 0, roughness: 0.5, depthWrite: false,
  polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1,
});
const foam = new THREE.Mesh(foamGeo, foamMat);
foam.position.set(GATE.x1, F, 0); foam.renderOrder = 3; foam.frustumCulled = false; foam.visible = false;
scene.add(foam);
function updateFoam(Lj, surfAt) {
  const a = foamGeo.attributes.position.array;
  for (let i = 0; i < a.length; i += 3) {
    const x = GATE.x1 + foamBase[i] * Lj, z = foamBase[i + 2] * 10.6;
    a[i + 1] = surfAt(x, z) + 0.03;
  }
  foamGeo.attributes.position.needsUpdate = true;
  foamGeo.computeVertexNormals();
  foam.scale.set(Lj, 1, 10.6);
}

// tirai air pelimpah (lengkung parabola)
const curtainGeo = new THREE.PlaneGeometry(1, 1, 1, 14);
const curtainTex = streakTex.clone(); curtainTex.needsUpdate = true;
curtainTex.wrapS = curtainTex.wrapT = THREE.RepeatWrapping; curtainTex.rotation = Math.PI / 2; curtainTex.center.set(0.5, 0.5);
const curtain = new THREE.Mesh(curtainGeo, new THREE.MeshBasicMaterial({ map: curtainTex, transparent: true, opacity: 0.7, side: THREE.DoubleSide, depthWrite: false }));
curtain.frustumCulled = false;
curtain.renderOrder = 2;
curtain.visible = false;
scene.add(curtain);

// pipa masuk & aliran pengisian
{
  const pm = M.milk;
  const pipe = (r, len, x, y, z, rot) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 24), pm);
    m.position.set(x, y, z); if (rot === 'x') m.rotation.x = Math.PI / 2;
    m.castShadow = true; scene.add(m); return m;
  };
  pipe(0.38, 17.9, -20.5, (F + 19.4) / 2, -8.5);            // tegak dari alas (belakang wadah)
  pipe(0.38, 9.5, -20.5, 19.4, -3.75, 'x');                 // mendatar di atas hulu
  for (const z of [-8.5, 1]) { const el = new THREE.Mesh(new THREE.SphereGeometry(0.42, 20, 14), pm); el.position.set(-20.5, 19.4, z); scene.add(el); }
  pipe(0.38, 1.6, -20.5, 18.6, 1);                          // nosel ke bawah
  milkBox(-21.6, -19.4, F, F + 0.4, -9.6, -7.4, 0.1);       // dudukan pipa
}
const streamTex = streakTex.clone(); streamTex.needsUpdate = true;
streamTex.wrapS = streamTex.wrapT = THREE.RepeatWrapping; streamTex.rotation = Math.PI / 2; streamTex.center.set(0.5, 0.5);
const stream = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.2, 1, 16, 1, true),
  new THREE.MeshBasicMaterial({ map: streamTex, transparent: true, opacity: 0.75, depthWrite: false }));
stream.renderOrder = 2;
stream.visible = false;
scene.add(stream);

/* ---------------------------------------------------------------------
   10. PARTIKEL (semburan, gelembung, tetesan pelimpah, percikan)
   --------------------------------------------------------------------- */
const MAXP = 1600;
const P = {
  x: new Float32Array(MAXP), y: new Float32Array(MAXP), z: new Float32Array(MAXP),
  vx: new Float32Array(MAXP), vy: new Float32Array(MAXP), vz: new Float32Array(MAXP),
  life: new Float32Array(MAXP), max: new Float32Array(MAXP), k: new Uint8Array(MAXP), n: 0,
};
const K_JET = 0, K_DROP = 1, K_SPL = 2;
const pGeo = new THREE.BufferGeometry();
const pPos = new Float32Array(MAXP * 3), pCol = new Float32Array(MAXP * 3);
pGeo.setAttribute('position', new THREE.BufferAttribute(pPos, 3));
pGeo.setAttribute('color', new THREE.BufferAttribute(pCol, 3));
const dotTex = canvasTex(64, 64, (c, w) => {
  const gr = c.createRadialGradient(w / 2, w / 2, 0, w / 2, w / 2, w / 2);
  gr.addColorStop(0, 'rgba(255,255,255,1)'); gr.addColorStop(0.5, 'rgba(255,255,255,0.8)'); gr.addColorStop(1, 'rgba(255,255,255,0)');
  c.fillStyle = gr; c.fillRect(0, 0, w, w);
});
const points = new THREE.Points(pGeo, new THREE.PointsMaterial({
  size: 0.2, map: dotTex, vertexColors: true, transparent: true, opacity: 0.85, depthWrite: false, sizeAttenuation: true,
}));
points.frustumCulled = false;
points.renderOrder = 2;
scene.add(points);
const acc = { jet: 0, drop: 0, spl: 0 };

function spawn(k, x, y, z, vx, vy, vz, max) {
  if (P.n >= MAXP) return;
  const i = P.n++;
  P.k[i] = k; P.x[i] = x; P.y[i] = y; P.z[i] = z; P.vx[i] = vx; P.vy[i] = vy; P.vz[i] = vz; P.life[i] = 0; P.max[i] = max;
}

function updateParticles(dt) {
  // semburan hanya bila pintu terbuka DAN debit > 0
  const aE = Math.min(S.lift, S.hu);
  if (S.open > 0 && S.Q > 0.3 && aE > 0.02) {
    const dh = Math.max(0.01, S.hu - Math.max(S.hd, aE / 2));
    const vj = 4 + 0.12 * Math.sqrt(2 * g * dh);
    acc.jet += dt * Math.min(150, S.Q * 0.9);
    while (acc.jet >= 1) {
      acc.jet--;
      spawn(K_JET, GATE.x1 + 0.15, F + 0.05 + rand() * aE * 0.9, (rand() - 0.5) * 10.6,
        vj * (0.5 + 0.55 * rand()), (rand() - 0.3) * 1.2, (rand() - 0.5) * 0.8, 0.8 + rand() * 0.9);
    }
  } else acc.jet = 0;

  if (S.Qs > 1) {
    acc.drop += dt * Math.min(90, S.Qs * 0.8);
    const hs = S.hd - HILIR.lip;
    while (acc.drop >= 1) {
      acc.drop--;
      spawn(K_DROP, HILIR.x1 + 0.05, F + HILIR.lip + rand() * hs, (rand() - 0.5) * 10.6,
        1 + rand() * 2.5, rand() * 0.5, 0, 1.2);
    }
  } else acc.drop = 0;

  // tetesan dari nosel saluran buang hilir
  if (S.Qout > 0.3) {
    acc.out = (acc.out || 0) + dt * Math.min(40, S.Qout * 2.5);
    while (acc.out >= 1) {
      acc.out--;
      spawn(K_DROP, HILIR.x1 + 0.05, F + 0.06, (rand() - 0.5) * 10.6,
        0.6 + Math.sqrt(S.hd) * 1.5 + rand() * 0.4, 0, 0, 0.5);
    }
  } else acc.out = 0;

  if (S.fillQ > 5) {
    acc.spl += dt * 60;
    while (acc.spl >= 1) {
      acc.spl--;
      const a = rand() * Math.PI * 2, sp = 1.5 + rand() * 3;
      spawn(K_SPL, -20.5, F + S.hu, 1, Math.cos(a) * sp, 2.5 + rand() * 4, Math.sin(a) * sp, 1);
    }
  } else acc.spl = 0;

  let w = 0;
  const surfD = F + S.hd, surfU = F + S.hu;
  for (let i = 0; i < P.n; i++) {
    P.life[i] += dt;
    let alive = P.life[i] < P.max[i];
    const k = P.k[i];
    if (k === K_JET) {
      const under = P.y[i] < surfD;
      if (under) { P.vx[i] *= Math.pow(0.3, dt); P.vy[i] += (1.6 - P.vy[i] * 1.5) * dt; }
      else P.vy[i] -= 40 * dt;
      if (P.y[i] < F + 0.05) { P.y[i] = F + 0.05; P.vy[i] = Math.abs(P.vy[i]) * 0.3; }
      if (P.x[i] > HILIR.x1 - TW - 0.2) alive = false;
      if (under && P.y[i] > surfD - 0.04 && P.vy[i] > 0) alive = false;
    } else if (k === K_DROP) {
      P.vy[i] -= 60 * dt;
      if (P.y[i] < F - 0.2) alive = false;
    } else {
      P.vy[i] -= 50 * dt;
      if (P.vy[i] < 0 && P.y[i] < surfU - 0.05) alive = false;
    }
    P.x[i] += P.vx[i] * dt; P.y[i] += P.vy[i] * dt; P.z[i] += P.vz[i] * dt;
    if (alive && w !== i) {
      P.k[w] = P.k[i]; P.x[w] = P.x[i]; P.y[w] = P.y[i]; P.z[w] = P.z[i];
      P.vx[w] = P.vx[i]; P.vy[w] = P.vy[i]; P.vz[w] = P.vz[i]; P.life[w] = P.life[i]; P.max[w] = P.max[i];
    }
    if (alive) w++;
  }
  P.n = w;

  for (let i = 0; i < P.n; i++) {
    pPos[i * 3] = P.x[i]; pPos[i * 3 + 1] = P.y[i]; pPos[i * 3 + 2] = P.z[i];
    const fade = 1 - P.life[i] / P.max[i];
    const bubble = P.k[i] === K_JET && P.y[i] < surfD;
    const c = bubble ? [0.9, 0.96, 1] : [0.45, 0.72, 1];
    pCol[i * 3] = lerp(0.95, c[0], fade); pCol[i * 3 + 1] = lerp(0.97, c[1], fade); pCol[i * 3 + 2] = lerp(1, c[2], fade);
  }
  pGeo.setDrawRange(0, P.n);
  pGeo.attributes.position.needsUpdate = true;
  pGeo.attributes.color.needsUpdate = true;
}

/* ---------------------------------------------------------------------
   11. GELOMBANG ULTRASONIK
   --------------------------------------------------------------------- */
const pulses = [];
const ringGeo = new THREE.RingGeometry(0.62, 0.74, 40);
for (let i = 0; i < 8; i++) {
  const m = new THREE.Mesh(ringGeo, new THREE.MeshBasicMaterial({ color: 0x14b3e6, transparent: true, opacity: 0, side: THREE.DoubleSide, depthWrite: false }));
  m.rotation.x = -Math.PI / 2; m.visible = false; m.renderOrder = 2;
  scene.add(m);
  pulses.push({ mesh: m, t0: -99 });
}
let pulseIdx = 0;
function emitPulse() { pulses[pulseIdx].t0 = time; pulseIdx = (pulseIdx + 1) % pulses.length; }
const cone = new THREE.Mesh(new THREE.CylinderGeometry(0.75, 1.6, 1, 32, 1, true),
  new THREE.MeshBasicMaterial({ color: 0x14b3e6, transparent: true, opacity: 0.06, depthWrite: false, side: THREE.DoubleSide }));
cone.renderOrder = 2;
scene.add(cone);

function updatePulses() {
  const surf = F + S.hu, d = Math.max(0.3, SENSOR.face - surf), tr = 0.32;
  cone.scale.set(1, d, 1);
  cone.position.set(SENSOR.trig, SENSOR.face - d / 2, 0);
  for (const p of pulses) {
    const age = time - p.t0, m = p.mesh;
    if (age < 0 || age > tr * 2) { m.visible = false; continue; }
    m.visible = true;
    if (age < tr) {
      const f = age / tr;
      m.position.set(SENSOR.trig, SENSOR.face - f * d, 0);
      m.scale.setScalar(1 + f * 1.6);
      m.material.color.setHex(0x14b3e6);
      m.material.opacity = 0.85 * (1 - f * 0.5);
    } else {
      const f = (age - tr) / tr;
      m.position.set(SENSOR.echo, surf + f * d, 0);
      m.scale.setScalar(2.6 - f * 1.6);
      m.material.color.setHex(0x7a5be6);
      m.material.opacity = 0.7 * (1 - f * 0.4);
    }
  }
}

/* ---------------------------------------------------------------------
   12. SINKRONISASI SCENE DENGAN STATE
   --------------------------------------------------------------------- */
const sevColor = [new THREE.Color(0xcfe8ff), new THREE.Color(0xe7a92a), new THREE.Color(0xe8504b)];
function syncScene() {
  // pintu & mekanisme
  gateMesh.position.y = F + S.lift;
  const holeY = F + S.lift + GATE.h - GATE.holeDrop;
  gatePin.position.set((GATE.x0 - 0.15 + SERVO.rodX + 0.2) / 2, holeY, 0);
  hornPivot.rotation.z = S.ang * Math.PI / 180;
  const [tz, ty] = hornTip(S.ang);
  const dy = ty - holeY, dz = tz;
  const len = Math.hypot(dy, dz);
  rod.scale.set(1, len + 0.5, 1);
  rod.position.set(SERVO.rodX, (ty + holeY) / 2, tz / 2);
  rod.rotation.x = Math.atan2(dz, dy);
  tipPin.position.set(SERVO.hornX + 0.3, ty, tz);

  // air
  const flowF = Math.min(1, Math.abs(S.Q) / 150);
  updateWater(wHulu, S.hu, (x) => S.ampU * (1 + 1.4 * flowF * Math.exp(-(HULU.x1 - x) / 3)), 0);
  updateWater(wCulv, Math.min(S.hu, CULV_H - 0.05), () => 0.02 + 0.03 * flowF, 0.7);
  updateWater(wGap, S.open > 0 ? Math.min(S.lift, Math.max(S.hu, S.hd), CULV_H - 0.05) : 0, () => 0, 0);
  // muka air hilir = maks(profil semburan yang menipis, terjunan bebas di ambang ujung)
  const aEj = Math.min(S.lift, S.hu);
  const flowing = S.open > 0 && S.Q > 0.3 && aEj > 0.02;
  const Lj = 3 + 9 * Math.min(1, S.Q / 150);
  const jStart = Math.max(aEj * 0.8, S.hd + 0.05);
  const jetProf = (x) => {
    const u = (x - GATE.x1) / Lj;
    if (!flowing || u < 0 || u > 1.3) return 0;
    return S.hd + (jStart - S.hd) * Math.exp(-3.2 * u) + Math.sin(u * 22 - time * 16) * 0.05 * aEj * Math.max(0, 1 - u);
  };
  const xEnd = HILIR.x1 - TW, dropLen = 2.4;
  const hEnd = S.hd > HILIR.lip ? HILIR.lip + (S.hd - HILIR.lip) * 0.55 : S.hd;
  const hLevel = (x) => {
    const u = clamp((x - (xEnd - dropLen)) / dropLen, 0, 1);
    return Math.max(lerp(S.hd, hEnd, u * u * (3 - 2 * u)), jetProf(x));
  };
  const hAmp = (x) => S.ampD * (1 + 2.4 * flowF * Math.exp(-(x - GATE.x1) / 4)) * (x > xEnd - dropLen ? 0.4 : 1);
  updateWater(wHilir, flowing ? Math.max(S.hd, 0.05) : S.hd, hAmp, 3.3, hLevel);

  // buih semburan mengikuti muka air hilir
  if (flowing) {
    foam.visible = true;
    updateFoam(Lj, (x, z) => { const lv = hLevel(x); return lv + wave(x, z, time + 3.3, Math.min(hAmp(x), lv * 0.3)); });
    foamMat.opacity = 0.16 + 0.38 * Math.min(1, S.Q / 120);
    foamMap.offset.x -= (0.25 + S.Q / 200) * 0.016;
  } else foam.visible = false;

  // tirai pelimpah
  const hs = S.hd - HILIR.lip;
  if (hs > 0.02 && S.Qs > 0.5) {
    curtain.visible = true;
    const pos = curtainGeo.attributes.position;
    const v = 1.2 + 3 * Math.sqrt(hs), gv = 70, y0 = F + HILIR.lip + hs * 0.45;
    const tEnd = Math.sqrt(2 * (y0 - (F - 0.2)) / gv);
    for (let i = 0; i < pos.count; i++) {
      const row = Math.floor(i / 2), col = i % 2;
      const t = tEnd * row / 14;
      pos.setXYZ(i, HILIR.x1 + v * t, y0 - 0.5 * gv * t * t, col ? -5.3 : 5.3);
    }
    pos.needsUpdate = true;
    curtainTex.offset.y += 0.03;
    curtain.material.opacity = 0.35 + 0.4 * Math.min(1, S.Qs / 60);
  } else curtain.visible = false;
  troughWater.material.opacity = lerp(troughWater.material.opacity, S.Qs + S.Qout > 0.5 ? 0.6 : 0, 0.05);

  // aliran pengisian dari pipa
  if (S.fillQ > 5) {
    const top = 17.8, bot = F + S.hu, h = Math.max(0.1, top - bot);
    stream.visible = true;
    stream.scale.set(1, h, 1);
    stream.position.set(-20.5, (top + bot) / 2, 1);
    streamTex.offset.x += 0.05;
  } else stream.visible = false;

  // riak halus: geser normal map air
  WATER_N.offset.x += 0.0009; WATER_N.offset.y += 0.0006;

  // tepi akrilik hulu berpendar sesuai status
  const pulse = S.sev === 2 ? 0.5 + 0.5 * Math.sin(time * 6) : 1;
  huluEdge.color.copy(sevColor[S.sev]);
  huluEdge.opacity = S.sev ? 0.6 + 0.4 * pulse : 0.9;

  updatePulses();
}

/* ---------------------------------------------------------------------
   13. UI — SLIDER VOLUME, MODE, SLIDER PINTU, KAMERA
   --------------------------------------------------------------------- */
const vs = $('#vslider'), vsFill = $('#vsFill'), vsThumb = $('#vsThumb'), vsBubble = $('#vsBubble');
const SNAPS = [0, 50, 75, 100], SNAP_R = 3;            // titik snap & radius tarik (%)
let vsDrag = false, vsVal = 0;
const volBase = () => clamp((S.fillTo !== null ? S.fillTo : S.hu) / HMAX * 100, 0, 100);

function setVolume(pct) {
  pct = clamp(pct, 0, 100);
  S.fillTo = pct / 100 * HMAX;
  vsVal = pct;
}
function snapValue(v) {
  for (const p of SNAPS) if (Math.abs(v - p) <= SNAP_R) return { v: p, snapped: true };
  return { v, snapped: false };
}
function vsFromPointer(e) {
  const r = vs.getBoundingClientRect();
  const raw = clamp((e.clientX - r.left) / r.width * 100, 0, 100);
  const { v, snapped } = snapValue(raw);
  vs.classList.toggle('snapped', snapped);
  setVolume(Math.round(v));
}
vs.addEventListener('pointerdown', (e) => {
  if (e.target.closest('.vs-snaps')) return;
  vsDrag = true; vs.classList.add('dragging'); vs.setPointerCapture(e.pointerId); vs.focus(); vsFromPointer(e);
});
vs.addEventListener('pointermove', (e) => { if (vsDrag) vsFromPointer(e); });
const vsEnd = () => { vsDrag = false; vs.classList.remove('dragging', 'snapped'); };
vs.addEventListener('pointerup', vsEnd);
vs.addEventListener('pointercancel', vsEnd);
vs.addEventListener('wheel', (e) => { e.preventDefault(); setVolume(Math.round(volBase()) + (e.deltaY < 0 ? 1 : -1)); }, { passive: false });
vs.addEventListener('keydown', (e) => {
  const map = { ArrowUp: 1, ArrowRight: 1, ArrowDown: -1, ArrowLeft: -1, PageUp: 5, PageDown: -5 };
  if (e.key in map) { e.preventDefault(); setVolume(Math.round(volBase()) + map[e.key]); }
  if (e.key === 'Home') setVolume(0);
  if (e.key === 'End') setVolume(100);
});
document.querySelectorAll('.vs-snaps button').forEach((b) => b.addEventListener('click', () => setVolume(+b.dataset.snap)));
document.querySelectorAll('.step').forEach((b) => b.addEventListener('click', () => setVolume(Math.round(volBase()) + +b.dataset.step)));

const slider = $('#gateSlider');
function paintSlider(v) { slider.style.setProperty('--p', v + '%'); }
function setMode(m) {
  S.mode = m;
  document.querySelectorAll('#modeSeg button').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  slider.disabled = m === 'auto';
  if (m === 'manual') {
    S.manual = Math.round(S.open);
    slider.value = S.manual; paintSlider(S.manual);
    S.target = S.manual;
  } else S.target = STAGE_OPEN[S.stage];
  $('#gateSub').textContent = m === 'auto' ? 'Otomatis mengikuti sensor' : 'Geser untuk membuka pintu';
}
document.querySelectorAll('#modeSeg button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
slider.addEventListener('input', () => {
  if (S.mode !== 'manual') return;
  S.manual = +slider.value; S.target = S.manual; paintSlider(S.manual);
});

// reset kamera (animasi halus)
let camAnim = null;
$('#camReset').addEventListener('click', () => {
  camAnim = { t: 0, p0: camera.position.clone(), t0: controls.target.clone() };
});
function updateCamAnim(dt) {
  if (!camAnim) return;
  camAnim.t = Math.min(1, camAnim.t + dt / 0.9);
  const e = 1 - Math.pow(1 - camAnim.t, 3);
  camera.position.lerpVectors(camAnim.p0, CAM_HOME.pos, e);
  controls.target.lerpVectors(camAnim.t0, CAM_HOME.target, e);
  if (camAnim.t >= 1) camAnim = null;
}
controls.addEventListener('start', () => { camAnim = null; });

const SEV = [['normal', 'Normal'], ['siaga', 'Siaga'], ['bahaya', 'Bahaya']];
let uiAcc = 1;
function uiTick(dt) {
  uiAcc += dt;
  if (uiAcc < 0.05) return;
  uiAcc = 0;
  const pct = clamp(S.hu / HMAX * 100, 0, 100);
  const tgt = vsDrag ? vsVal : volBase();
  vsFill.style.width = pct.toFixed(2) + '%';                 // isi = level aktual (real-time)
  vsThumb.style.left = tgt.toFixed(2) + '%';                 // jempol = target volume
  vsBubble.textContent = Math.round(tgt) + '%';
  vs.setAttribute('aria-valuenow', Math.round(tgt));
  document.querySelectorAll('.vs-snaps button').forEach((b) => b.classList.toggle('on', Math.abs(+b.dataset.snap - tgt) < 0.5));
  $('#volOut').textContent = Math.round(pct) + '%';
  $('#volSub').textContent = `${S.hu.toFixed(1)} cm · ${(S.hu * AU / 1000).toFixed(2)} L`;
  const gp = Math.round(S.open);
  $('#gateOut').textContent = `${gp}% · ${Math.round(S.ang)}°`;
  if (S.mode === 'auto') { slider.value = gp; paintSlider(gp); }
  const st = $('#status');
  st.className = 'st ' + SEV[S.sev][0];
  st.querySelector('b').textContent = `${SEV[S.sev][1]} · ${(S.Q * 0.06).toFixed(1)} L/mnt`;
}

/* ---------------------------------------------------------------------
   14. LOOP
   --------------------------------------------------------------------- */
function onResize() {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
}
window.addEventListener('resize', onResize);

const clock = new THREE.Clock();
function frame() {
  const dt = Math.min(0.05, clock.getDelta());
  let rem = dt;
  while (rem > 1e-6) { const h = Math.min(1 / 120, rem); physics(h); rem -= h; }
  updateParticles(dt);
  syncScene();
  updateCamAnim(dt);
  controls.update();
  renderer.render(scene, camera);
  uiTick(dt);
}

setMode('auto');
sampleSensor();
renderer.setAnimationLoop(frame);
window.__damReady = true;
window.__dam = { S, setVolume, setMode, slider, camera, controls, gateFlow, liftAt, HMAX, HD_MAX, render: () => { syncScene(); controls.update(); renderer.render(scene, camera); return canvas.toDataURL(); }, step: (sec) => { for (let i = 0; i < sec * 120; i++) physics(1 / 120); } };   // hook debug/pengujian
$('#loading').classList.add('done');
