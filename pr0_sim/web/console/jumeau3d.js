/* PR0 · jumeau numérique 3D (Three.js r160)
   Toute la scène est construite dans le repère ROS (X est, Y nord, Z haut) sous un groupe « monde » tourné de -90°
   autour de X ; seule la caméra vit dans le repère Three.js (Y haut). Le rover est celui de la CAO SolidWorks :
   maillages et arbre cinématique servis par la console, articulations animées en direct (/pr0/joint_states). */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { Sky } from 'three/addons/objects/Sky.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';

const V = (x, y, z = 0) => new THREE.Vector3(x, z, -y);          // ROS -> Three.js
const aleat = graine => { let s = graine >>> 0; return () => (s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296; };
const lisse = t => t * t * (3 - 2 * t);
const angleNorm = a => Math.atan2(Math.sin(a), Math.cos(a));
const COUL = { malade: 0xdc3c3d, debut: 0xd28e05, traite: 0x338ced, marque: 0x7fd49a };

function texture(dessin, taille = 512, rep = [1, 1]) {
  const c = document.createElement('canvas'); c.width = c.height = taille;
  dessin(c.getContext('2d'), taille);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(rep[0], rep[1]);
  t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  return t;
}

function bruit(ctx, n, couleurs, rmin, rmax, alea) {
  for (let i = 0; i < n; i++) {
    ctx.fillStyle = couleurs[Math.floor(alea() * couleurs.length)];
    ctx.globalAlpha = 0.25 + alea() * 0.5;
    ctx.beginPath(); ctx.arc(alea() * ctx.canvas.width, alea() * ctx.canvas.height, rmin + alea() * (rmax - rmin), 0, 7); ctx.fill();
  }
  ctx.globalAlpha = 1;
}

/* Rosette de betterave procédurale : 9 feuilles nervurées, couleurs par sommet (base sombre, pointe claire). */
function geometrieRosette() {
  const pos = [], col = [], idx = [];
  const a = aleat(11), nf = 9, S = 7;
  for (let f = 0; f < nf; f++) {
    const az = f / nf * Math.PI * 2 + (a() - 0.5) * 0.35;
    const elev = (56 + a() * 18) * Math.PI / 180, L = 0.15 + a() * 0.05, W = 0.03 + a() * 0.01, chute = 0.012 + a() * 0.014;
    const ca = Math.cos(az), sa = Math.sin(az), base = pos.length / 3;
    for (let s = 0; s <= S; s++) {
      const t = s / S, r = t * L * Math.cos(elev) + 0.004, z = 0.012 + t * L * Math.sin(elev) - chute * t * t;
      const w = W * Math.pow(Math.sin(Math.PI * Math.min(1, t * 1.08 + 0.02)), 0.75) * (t < 0.12 ? 0.25 : 1);
      const cx = r * ca, cy = r * sa;
      const g = 0.55 + 0.45 * t;
      for (const [k, h, b] of [[-0.5, 0, 0.82], [0, 0.0045, 1.0], [0.5, 0, 0.82]]) {
        pos.push(cx - sa * w * k, cy + ca * w * k, z + h * w / W);
        col.push(0.13 * g * b + 0.02, (0.36 + 0.18 * t) * b, 0.1 * g * b);
      }
      if (s > 0) {
        const p = base + (s - 1) * 3, q = base + s * 3;
        idx.push(p, q, p + 1, p + 1, q, q + 1, p + 1, q + 1, p + 2, p + 2, q + 1, q + 2);
      }
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  g.setIndex(idx); g.computeVertexNormals();
  return g;
}

export class Jumeau {
  constructor(hote, plan, manifeste, binaire, rappels = {}, champ = null, decor = null) {
    this.hote = hote; this.plan = plan; this.rappels = rappels;
    this.qualite = localStorage.getItem('pr0_qualite') || 'haute';
    this.mode = 'orbite';
    this.calquesEtat = { trajectoire: true, route: true, champCamera: true, portee: true };
    this.cible = { pose: null, joints: {} };
    this.affiche = { pose: null, joints: {} };
    this.outil = {};
    this.selection = null;
    this.carte = new Map(); this.traites = new Set(); this.verite = null;
    this.horloge = new THREE.Clock();
    this.initRendu();
    if (decor) this.construireDecorGazebo(decor); else this.construireDecor();
    this.construirePlantes(champ);
    this.construireRobot(manifeste, binaire);
    this.construireAides();
    this.installerControles();
    this.vueInitiale();
    new ResizeObserver(() => this.redimensionner()).observe(hote);
    this.redimensionner();
    this.renderer.setAnimationLoop(() => this.boucle());
  }

  /* ---------------------------------------------------------------- rendu */
  initRendu() {
    const r = this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance', preserveDrawingBuffer: true });
    r.setPixelRatio(Math.min(devicePixelRatio, this.qualite === 'haute' ? 2 : 1));
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping; r.toneMappingExposure = 0.82;
    r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.domElement.className = 'gl'; r.domElement.tabIndex = 0;
    this.hote.appendChild(r.domElement);
    const s = this.scene = new THREE.Scene();
    const pm = new THREE.PMREMGenerator(r);
    s.environment = pm.fromScene(new RoomEnvironment(r), 0.04).texture;
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.02, 600);
    this.monde = new THREE.Group(); this.monde.rotation.x = -Math.PI / 2; s.add(this.monde);
    // ciel physique et soleil de fin de matinée (ombres longues vers le nord-est)
    const soleil = V(0.42, -0.78, 0.5).normalize();
    const sky = new Sky(); sky.scale.setScalar(500);
    const u = sky.material.uniforms;
    u.turbidity.value = 5.5; u.rayleigh.value = 1.4; u.mieCoefficient.value = 0.004; u.mieDirectionalG.value = 0.82;
    u.sunPosition.value.copy(soleil);
    s.add(sky);
    s.fog = new THREE.Fog(0xb7c9d3, 22, 90);
    s.add(new THREE.HemisphereLight(0xdcecff, 0x3b4a2c, 0.55));
    const sun = this.soleil = new THREE.DirectionalLight(0xfff0d8, 2.6);
    const centre = V(1.0, 0.45, 0);
    sun.position.copy(centre).addScaledVector(soleil, 12); sun.target.position.copy(centre);
    sun.castShadow = true;
    const t = this.qualite === 'haute' ? 4096 : 2048;
    sun.shadow.mapSize.set(t, t);
    Object.assign(sun.shadow.camera, { left: -4.2, right: 4.2, top: 3.4, bottom: -3.4, near: 2, far: 30 });
    sun.shadow.bias = -0.00025; sun.shadow.normalBias = 0.012;
    s.add(sun, sun.target);
    this.composer = new EffectComposer(r);
    this.composer.addPass(new RenderPass(s, this.camera));
    this.bloom = new UnrealBloomPass(new THREE.Vector2(256, 256), 0.32, 0.55, 0.92);
    this.composer.addPass(this.bloom);
    this.composer.addPass(new OutputPass());
  }

  /* ---------------------------------------------------------------- décor converti depuis le monde Gazebo
     Primitives, maillages, matériaux, textures et poses identiques à ceux de Gazebo (voir construire_decor côté console).
     Seul ajout : une prairie lointaine sous le sol Gazebo, pour que l'horizon ne s'arrête pas au bord du terrain. */
  construireDecorGazebo([man, bin]) {
    const a = aleat(3), tl = new THREE.TextureLoader(), textures = {}, geos = {};
    const herbe = texture((c, n) => {
      c.fillStyle = '#466f30'; c.fillRect(0, 0, n, n);
      bruit(c, 2200, ['#527d36', '#3b6327', '#5d8a3d', '#33561f'], 1, 5, a);
    }, 256, [80, 80]);
    const prairie = new THREE.Mesh(new THREE.PlaneGeometry(240, 240), new THREE.MeshStandardMaterial({ map: herbe, roughness: 1, envMapIntensity: 0.2 }));
    prairie.position.z = -0.02; prairie.receiveShadow = true; this.monde.add(prairie);
    const tex = url => textures[url] || (textures[url] = (() => {
      const t = tl.load(url); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8; return t;
    })());
    for (const [uri, d] of Object.entries(man.maillages)) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bin, d.pos, d.n * 3), 3));
      g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(bin, d.nrm, d.n * 3), 3));
      g.setAttribute('uv', new THREE.BufferAttribute(new Float32Array(bin, d.uv, d.n * 2), 2));
      geos[uri] = g;
    }
    for (const v of man.visuels) {
      let g;
      if (v.type === 'boite') g = new THREE.BoxGeometry(...v.taille);
      else if (v.type === 'cylindre') { g = new THREE.CylinderGeometry(v.rayon, v.rayon, v.longueur, 32); g.rotateX(Math.PI / 2); }
      else if (v.type === 'sphere') g = new THREE.SphereGeometry(v.rayon, 32, 16);
      else g = geos[v.maillage];
      if (!g) continue;
      const m = v.mat, carte = m.texture ? tex(m.texture) : null, emis = Math.max(...m.emissif);
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color().setRGB(...m.couleur, THREE.SRGBColorSpace), map: carte, roughness: Math.max(0.05, m.rugosite), metalness: m.metal,
        emissive: new THREE.Color(...m.emissif), emissiveMap: emis > 0 ? carte : null, emissiveIntensity: emis > 0.3 ? 2.2 : 1,
        transparent: m.opacite < 0.99, opacity: m.opacite, side: v.type === 'maillage' ? THREE.DoubleSide : THREE.FrontSide, envMapIntensity: 0.35 });
      const me = new THREE.Mesh(g, mat);
      me.matrixAutoUpdate = false; me.matrix.fromArray(v.m);
      if (v.echelle) me.matrix.multiply(new THREE.Matrix4().makeScale(...v.echelle));
      me.castShadow = v.ombre; me.receiveShadow = true;
      this.monde.add(me);
    }
  }

  /* ---------------------------------------------------------------- décor dessiné (repli si le monde Gazebo n'est pas servi) */
  construireDecor() {
    const P = this.plan, m = this.monde, a = aleat(3);
    const herbe = texture((c, n) => {
      c.fillStyle = '#3f6a2a'; c.fillRect(0, 0, n, n);
      bruit(c, 2600, ['#4f7d33', '#355c22', '#5a8a3a', '#2f5220', '#6b9a45'], 1, 5, a);
      for (let i = 0; i < 3500; i++) { c.strokeStyle = a() < 0.5 ? '#6f9f47' : '#2c4d1d'; c.globalAlpha = 0.35; c.beginPath();
        const x = a() * n, y = a() * n; c.moveTo(x, y); c.lineTo(x + (a() - 0.5) * 4, y - 3 - a() * 5); c.stroke(); }
      c.globalAlpha = 1;
    }, 512, [60, 60]);
    const sol = new THREE.Mesh(new THREE.PlaneGeometry(220, 220), new THREE.MeshStandardMaterial({ map: herbe, roughness: 1, envMapIntensity: 0.25 }));
    sol.position.set(1, 0.5, -0.003); sol.receiveShadow = true; m.add(sol);
    // planche de culture : terre travaillée, sillons dans l'axe des rangs
    const terre = texture((c, n) => {
      c.fillStyle = '#4a3121'; c.fillRect(0, 0, n, n);
      bruit(c, 4200, ['#5b3d28', '#3c2718', '#6b4a32', '#2f1e13', '#7a5a40'], 0.8, 3.2, a);
      for (let k = 0; k < 4; k++) { const y = (k + 0.5) * n / 4; const g = c.createLinearGradient(0, y - 22, 0, y + 22);
        g.addColorStop(0, 'rgba(0,0,0,0)'); g.addColorStop(0.5, 'rgba(20,12,6,.35)'); g.addColorStop(1, 'rgba(0,0,0,0)'); c.fillStyle = g; c.fillRect(0, y - 22, n, 44); }
    }, 512, [1, 1]);
    const xa = -1.45, xb = 3.85, ya = -0.62, yb = 1.52;
    terre.repeat.set((xb - xa) / 0.6, (yb - ya) / 0.6);
    terre.offset.set(0, ((P.y0 - ya) / 0.6) % 1 - 0.125);
    const planche = new THREE.Mesh(new THREE.PlaneGeometry(xb - xa, yb - ya), new THREE.MeshStandardMaterial({ map: terre, roughness: 0.97, envMapIntensity: 0.2 }));
    planche.position.set((xa + xb) / 2, (ya + yb) / 2, 0); planche.receiveShadow = true; m.add(planche);
    const bois = new THREE.MeshStandardMaterial({ color: 0x9a7552, roughness: 0.85, envMapIntensity: 0.3 });
    const bord = (x, y, lx, ly) => { const b = new THREE.Mesh(new THREE.BoxGeometry(lx, ly, 0.08), bois); b.position.set(x, y, 0.04); b.castShadow = b.receiveShadow = true; m.add(b); };
    bord((xa + xb) / 2, yb, xb - xa + 0.03, 0.03); bord((xa + xb) / 2, ya, xb - xa + 0.03, 0.03);
    bord(xa, (ya + yb) / 2, 0.03, yb - ya); bord(xb, (ya + yb) / 2, 0.03, yb - ya);
    const orange = new THREE.MeshStandardMaterial({ color: 0xe08a1e, roughness: 0.6 });
    for (const yp of P.passes) for (const s of [-1, 1]) for (const x of [-0.25, 2.65]) {
      const p = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.18, 10), orange);
      p.rotation.x = Math.PI / 2; p.position.set(x, yp + s * 0.225, 0.09); p.castShadow = true; m.add(p);
    }
    // station de recharge
    const beton = new THREE.MeshStandardMaterial({ color: 0x8b8d88, roughness: 0.92, envMapIntensity: 0.3 });
    const dalle = new THREE.Mesh(new THREE.BoxGeometry(0.95, 0.8, 0.006), beton); dalle.position.set(-0.62, 0, 0.003); dalle.receiveShadow = true; m.add(dalle);
    const jaune = new THREE.MeshStandardMaterial({ color: 0xf2c014, roughness: 0.6 });
    for (let i = 0; i < 5; i++) for (const s of [-1, 1]) { const b = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.03, 0.002), jaune); b.position.set(-0.92 + 0.15 * i, s * 0.37, 0.0065); m.add(b); }
    const gris = new THREE.MeshStandardMaterial({ color: 0x2b3034, metalness: 0.6, roughness: 0.38 });
    const borne = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.22, 0.44), gris); borne.position.set(-1.18, 0, 0.22); borne.castShadow = true; m.add(borne);
    const toit = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.3, 0.02), gris); toit.position.set(-1.16, 0, 0.45); toit.castShadow = true; m.add(toit);
    this.ecranStation = new THREE.Mesh(new THREE.BoxGeometry(0.004, 0.13, 0.07), new THREE.MeshStandardMaterial({ color: 0x2bff7a, emissive: 0x19e866, emissiveIntensity: 1.6 }));
    this.ecranStation.position.set(-1.118, 0, 0.33); m.add(this.ecranStation);
    // panneau de la piste
    const pan = texture((c, n) => {
      c.fillStyle = '#1c2e1b'; c.fillRect(0, 0, n, n / 2); c.strokeStyle = '#8cc9a0'; c.lineWidth = 6; c.strokeRect(10, 10, n - 20, n / 2 - 20);
      c.fillStyle = '#2f6b2a'; c.fillRect(10, 10, n - 20, 64); c.fillStyle = '#fff'; c.textAlign = 'center';
      c.font = 'bold 46px Segoe UI, sans-serif'; c.fillText('PR0 · PROTOTYPE 0', n / 2, 60);
      c.font = '28px Segoe UI, sans-serif'; c.fillStyle = '#cfe9d6'; c.fillText('Rover agricole 3 × 3 · Rév. C', n / 2, 128);
      c.font = '22px Segoe UI, sans-serif'; c.fillStyle = '#a9c7b3';
      c.fillText('9 rangs · 333 betteraves · échelle 1:3', n / 2, 172); c.fillText('Traitement localisé de la cercosporiose', n / 2, 208);
    }, 1024, [1, 1]);
    pan.repeat.set(1, 0.5); pan.offset.set(0, 0.5); pan.wrapT = THREE.ClampToEdgeWrapping;
    const panneau = new THREE.Group(); panneau.position.set(-1.78, 0.95, 0); panneau.rotation.z = -0.1; m.add(panneau);
    const face = new THREE.Mesh(new THREE.PlaneGeometry(0.84, 0.42), new THREE.MeshStandardMaterial({ map: pan, roughness: 0.9, emissive: 0xffffff, emissiveMap: pan, emissiveIntensity: 0.08 }));
    face.rotation.x = Math.PI / 2; face.position.set(0, -0.012, 0.68); panneau.add(face);
    const dos = new THREE.Mesh(new THREE.BoxGeometry(0.86, 0.02, 0.44), bois); dos.position.set(0, 0.002, 0.68); dos.castShadow = true; panneau.add(dos);
    for (const s of [-1, 1]) { const pied = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.03, 0.7), bois); pied.position.set(s * 0.36, 0.01, 0.35); pied.castShadow = true; panneau.add(pied); }
    // hangar, haies et arbres (faible détail, ombres portées)
    const tole = new THREE.MeshStandardMaterial({ color: 0x41504a, metalness: 0.55, roughness: 0.45 });
    const hangar = new THREE.Group(); hangar.position.set(-5.4, 0.45, 0); m.add(hangar);
    const mur = new THREE.Mesh(new THREE.BoxGeometry(4.0, 5.4, 2.6), tole); mur.position.z = 1.3; mur.castShadow = mur.receiveShadow = true; hangar.add(mur);
    const toiture = new THREE.Mesh(new THREE.CylinderGeometry(2.3, 2.3, 5.5, 24, 1, false, -Math.PI / 2, Math.PI), new THREE.MeshStandardMaterial({ color: 0x5d6b64, metalness: 0.6, roughness: 0.4, side: THREE.DoubleSide }));
    toiture.position.z = 2.6; toiture.scale.set(0.87, 1, 0.35); toiture.castShadow = true; hangar.add(toiture);
    const porte = new THREE.Mesh(new THREE.PlaneGeometry(2.1, 2.4), new THREE.MeshStandardMaterial({ color: 0x1c2421, roughness: 0.7 }));
    porte.rotation.y = Math.PI / 2; porte.position.set(2.01, 0, 1.05); hangar.add(porte);
    const feuillage = new THREE.MeshStandardMaterial({ color: 0x2f5a24, roughness: 0.95, flatShading: true, envMapIntensity: 0.2 });
    const boule = new THREE.IcosahedronGeometry(1, 1);
    const haies = [];
    for (let x = -9; x <= 9; x += 0.75) haies.push([x + 0.5, 4.3 + (a() - 0.5) * 0.3, 0.75 + a() * 0.2]);
    for (let y = -6; y <= 4; y += 0.75) haies.push([8.9 + (a() - 0.5) * 0.3, y, 0.75 + a() * 0.2]);
    const arbres = [[5.8, 5.6], [-2.6, 6.2], [11.5, -3.0], [-9.5, 4.5], [12.0, 6.5], [-7.5, -5.5], [3.5, -7.5]];
    const nb = haies.length + arbres.length * 4;
    const inst = new THREE.InstancedMesh(boule, feuillage, nb); inst.castShadow = true; inst.receiveShadow = true;
    const mat = new THREE.Matrix4(), q = new THREE.Quaternion(), e = new THREE.Euler();
    let k = 0;
    for (const [x, y, r] of haies) { e.set(a(), a(), a()); mat.compose(new THREE.Vector3(x, y, r * 0.85), q.setFromEuler(e), new THREE.Vector3(r, r * 0.9, r)); inst.setMatrixAt(k++, mat); }
    const ecorce = new THREE.MeshStandardMaterial({ color: 0x4a3626, roughness: 0.95 });
    for (const [x, y] of arbres) {
      const tronc = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.24, 3.2, 8), ecorce); tronc.rotation.x = Math.PI / 2; tronc.position.set(x, y, 1.6); tronc.castShadow = true; m.add(tronc);
      for (let j = 0; j < 4; j++) { const r = 1.3 + a() * 0.7; e.set(a(), a(), a());
        mat.compose(new THREE.Vector3(x + (a() - 0.5) * 1.6, y + (a() - 0.5) * 1.6, 3.4 + a() * 1.6), q.setFromEuler(e), new THREE.Vector3(r, r, r * 0.85)); inst.setMatrixAt(k++, mat); }
    }
    for (let i = 0; i < nb; i++) inst.setColorAt(i, new THREE.Color().setHSL(0.27 + (a() - 0.5) * 0.04, 0.45, 0.2 + a() * 0.08));
    m.add(inst);
  }

  /* ---------------------------------------------------------------- 333 rosettes et marqueurs de diagnostic */
  construirePlantes(champ) {
    const P = this.plan, n = P.plants.length, a = aleat(21);
    this.index = new Map();
    // Rosettes : maillages et poses exacts du monde Gazebo si la console les fournit, sinon rosettes procédurales.
    this.instPlant = new Map(); this.hauteurs = new Map(); this.maillagesPlantes = [];
    const m4b = new THREE.Matrix4(), qb = new THREE.Quaternion(), zb = new THREE.Vector3(0, 0, 1);
    if (champ) {
      const [man, bin] = champ, tl = new THREE.TextureLoader();
      for (const [v, d] of Object.entries(man.variantes)) {
        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bin, d.pos, d.n * 3), 3));
        geo.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(bin, d.nrm, d.n * 3), 3));
        geo.setAttribute('uv', new THREE.BufferAttribute(new Float32Array(bin, d.uv, d.n * 2), 2));
        const tex = tl.load(d.texture); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
        const mat = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.78, side: THREE.DoubleSide, envMapIntensity: 0.4 });
        const liste = man.plants.filter(p => p[1] === v);
        const im = new THREE.InstancedMesh(geo, mat, Math.max(1, liste.length));
        im.count = liste.length; im.castShadow = true; im.receiveShadow = true;
        liste.forEach(([id, , x, y, lacet, sxy, sz], j) => {
          m4b.compose(new THREE.Vector3(x, y, 0), qb.setFromAxisAngle(zb, lacet), new THREE.Vector3(sxy, sxy, sz));
          im.setMatrixAt(j, m4b); im.setColorAt(j, new THREE.Color(1, 1, 1));
          this.instPlant.set(id, [im, j]); this.hauteurs.set(id, sz * d.hauteur);
        });
        this.maillagesPlantes.push(im); this.monde.add(im);
      }
    } else {
      const geo = geometrieRosette();
      const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.62, side: THREE.DoubleSide, envMapIntensity: 0.35 });
      const im = new THREE.InstancedMesh(geo, mat, n); im.castShadow = true; im.receiveShadow = true;
      P.plants.forEach(([id, x, y], i) => {
        const s = 0.95 + a() * 0.13;
        m4b.compose(new THREE.Vector3(x, y, 0), qb.setFromAxisAngle(zb, a() * Math.PI * 2), new THREE.Vector3(s, s, s * (0.92 + a() * 0.12)));
        im.setMatrixAt(i, m4b); im.setColorAt(i, new THREE.Color(1, 1, 1));
        this.instPlant.set(id, [im, i]); this.hauteurs.set(id, 0.2 * s);
      });
      this.maillagesPlantes.push(im); this.monde.add(im);
    }
    const proxy = new THREE.CylinderGeometry(0.055, 0.055, 0.23, 10); proxy.rotateX(Math.PI / 2); proxy.translate(0, 0, 0.115);
    this.cibles = new THREE.InstancedMesh(proxy, new THREE.MeshBasicMaterial({ visible: false }), n);
    const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), z = new THREE.Vector3(0, 0, 1);
    this.echelles = [];
    P.plants.forEach(([id, x, y], i) => {
      this.index.set(id, i);
      this.echelles.push((this.hauteurs.get(id) || 0.2) / 0.2);
      m4.makeTranslation(x, y, 0); this.cibles.setMatrixAt(i, m4);
    });
    this.monde.add(this.cibles);
    const em = (c, i) => new THREE.MeshStandardMaterial({ color: c, emissive: c, emissiveIntensity: i, roughness: 0.35, metalness: 0.1 });
    this.mMalade = new THREE.InstancedMesh(new THREE.OctahedronGeometry(0.024), em(COUL.malade, 0.9), n);
    const tetra = new THREE.ConeGeometry(0.022, 0.036, 3); tetra.rotateX(Math.PI / 2);
    this.mDebut = new THREE.InstancedMesh(tetra, em(COUL.debut, 0.9), n);
    const anneau = new THREE.RingGeometry(0.068, 0.082, 48);
    this.mTraite = new THREE.InstancedMesh(anneau, new THREE.MeshBasicMaterial({ color: 0x5aa8ff, transparent: true, opacity: 0.95, depthWrite: false }), n);
    this.mTrace = new THREE.InstancedMesh(new THREE.CircleGeometry(0.058, 40), new THREE.MeshBasicMaterial({ color: 0x2d7fe0, transparent: true, opacity: 0.38, depthWrite: false }), n);
    for (const mm of [this.mMalade, this.mDebut, this.mTraite, this.mTrace]) { mm.count = 0; mm.frustumCulled = false; this.monde.add(mm); }
    this.mTrace.renderOrder = 1; this.mTraite.renderOrder = 2;
    // sélection : anneau lumineux + faisceau
    this.sel = new THREE.Group(); this.sel.visible = false;
    const tore = new THREE.Mesh(new THREE.TorusGeometry(0.105, 0.004, 8, 64), new THREE.MeshBasicMaterial({ color: COUL.marque }));
    tore.position.z = 0.01; this.sel.add(tore);
    const faisceau = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.03, 0.9, 16, 1, true),
      new THREE.MeshBasicMaterial({ color: COUL.marque, transparent: true, opacity: 0.22, blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide }));
    faisceau.rotation.x = Math.PI / 2; faisceau.position.z = 0.45; this.sel.add(faisceau);
    this.selTore = tore;
    this.monde.add(this.sel);
  }

  /* ---------------------------------------------------------------- rover : maillages SolidWorks + cinématique */
  construireRobot(man, bin) {
    this.robot = new THREE.Group(); this.robot.position.set(-0.55, 0, 0.003); this.monde.add(this.robot);
    const groupes = { base_link: new THREE.Group() };
    this.robot.add(groupes.base_link);
    this.articulations = {};
    let reste = man.liens.slice(), garde = 0;
    while (reste.length && garde++ < 20) {
      reste = reste.filter(l => {
        if (!groupes[l.parent]) return true;
        const g = new THREE.Group(); g.position.fromArray(l.origine); groupes[l.parent].add(g); groupes[l.nom] = g;
        this.articulations[l.articulation] = { g, type: l.type, axe: new THREE.Vector3().fromArray(l.axe), origine: new THREE.Vector3().fromArray(l.origine) };
        return false;
      });
    }
    for (const mc of man.morceaux) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bin, mc.pos, mc.n * 3), 3));
      geo.setAttribute('normal', new THREE.BufferAttribute(new Int8Array(bin, mc.nrm, mc.n * 3), 3, true));
      const transp = mc.alpha < 0.99;
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color().setRGB(...mc.couleur, THREE.SRGBColorSpace), metalness: mc.metal, roughness: Math.max(0.12, mc.rugosite),
        transparent: transp, opacity: mc.alpha, depthWrite: !transp, side: THREE.DoubleSide, envMapIntensity: 0.9 });
      const me = new THREE.Mesh(geo, mat);
      me.castShadow = !transp; me.receiveShadow = true;
      if (transp) me.renderOrder = 3;
      (groupes[mc.lien] || groupes.base_link).add(me);
    }
    this.groupes = groupes;
  }

  /* ---------------------------------------------------------------- aides : trajectoire, route prévue, champ caméra, portée, jet */
  construireAides() {
    const P = this.plan;
    // trajectoire parcourue
    const N = 30000;
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 3), 3)); g.setDrawRange(0, 0);
    this.traj = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0xf3f7f4, transparent: true, opacity: 0.55 }));
    this.traj.frustumCulled = false; this.nTraj = 0; this.monde.add(this.traj);
    // route prévue (passes + tournières)
    const pts = []; const xs = P.x0 - P.x_sortie, xe = P.x0 + (P.nb_plants - 1) * P.pas + P.x_sortie;
    pts.push(new THREE.Vector3(P.station[0], P.station[1], 0.006));
    P.passes.forEach((y, k) => { const [a, b] = k % 2 ? [xe, xs] : [xs, xe]; pts.push(new THREE.Vector3(a, y, 0.006), new THREE.Vector3(b, y, 0.006)); });
    const gr = new THREE.BufferGeometry().setFromPoints(pts);
    this.route = new THREE.Line(gr, new THREE.LineDashedMaterial({ color: COUL.marque, dashSize: 0.05, gapSize: 0.04, transparent: true, opacity: 0.5 }));
    this.route.computeLineDistances(); this.monde.add(this.route);
    // champ de la caméra SC0874 (repère robot) projeté au sommet du couvert
    const p = Math.PI / 2 + P.cam_inclinaison, f = new THREE.Vector3(Math.cos(p), 0, -Math.sin(p)), up = new THREE.Vector3(Math.sin(p), 0, Math.cos(p));
    const left = new THREE.Vector3(0, 1, 0), th = Math.tan(P.cam_hfov / 2), tv = th / P.cam_ratio;
    const c = new THREE.Vector3(P.cam_x, 0, P.cam_z), zc = 0.85 * P.h_plante, coins = [];
    for (const [sh, sv] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) {
      const d = f.clone().addScaledVector(left, sh * th).addScaledVector(up, sv * tv);
      coins.push(c.clone().addScaledVector(d, (zc - c.z) / d.z));
    }
    this.champCam = new THREE.Group();
    const quad = new THREE.BufferGeometry().setFromPoints([coins[0], coins[1], coins[2], coins[0], coins[2], coins[3]]);
    this.champCam.add(new THREE.Mesh(quad, new THREE.MeshBasicMaterial({ color: 0x59c8ff, transparent: true, opacity: 0.1, depthWrite: false, side: THREE.DoubleSide })));
    const seg = []; for (const k of coins) seg.push(c, k); for (let i = 0; i < 4; i++) seg.push(coins[i], coins[(i + 1) % 4]);
    this.champCam.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(seg), new THREE.LineBasicMaterial({ color: 0x7fd8ff, transparent: true, opacity: 0.45 })));
    this.robot.add(this.champCam);
    // fenêtre de travail du portique (340 x 180 mm) au sommet du couvert
    const h = P.h_plante + 0.004, cx = P.course_x, cy = P.course_y;
    const cadre = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-cx, -cy, h), new THREE.Vector3(cx, -cy, h), new THREE.Vector3(cx, cy, h), new THREE.Vector3(-cx, cy, h)]),
      new THREE.LineDashedMaterial({ color: 0x5aa8ff, dashSize: 0.015, gapSize: 0.01 }));
    cadre.computeLineDistances();
    this.portee = new THREE.Group(); this.portee.add(cadre);
    this.reticule = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-0.02, 0, h), new THREE.Vector3(0.02, 0, h), new THREE.Vector3(0, -0.02, h), new THREE.Vector3(0, 0.02, h)]),
      new THREE.LineBasicMaterial({ color: 0xbfe0ff }));
    this.portee.add(this.reticule);
    this.robot.add(this.portee);
    // jet : cône d'eau (80°) + gouttelettes, sous la pointe de buse
    this.jet = new THREE.Group(); this.jet.visible = false; this.robot.add(this.jet);
    const R = Math.tan(P.angle_cone / 2) * P.distance_jet;
    const cone = new THREE.ConeGeometry(R, P.distance_jet, 40, 1, true); cone.rotateX(Math.PI / 2); cone.translate(0, 0, -P.distance_jet / 2);
    this.jet.add(new THREE.Mesh(cone, new THREE.MeshBasicMaterial({ color: 0x8cc8ff, transparent: true, opacity: 0.26, depthWrite: false, side: THREE.DoubleSide, blending: THREE.AdditiveBlending })));
    const nd = 260; this.gouttes = new Float32Array(nd * 4); const pg = new Float32Array(nd * 3); const al = aleat(5);
    for (let i = 0; i < nd; i++) { this.gouttes[i * 4] = al(); this.gouttes[i * 4 + 1] = al() * Math.PI * 2; this.gouttes[i * 4 + 2] = Math.sqrt(al()); this.gouttes[i * 4 + 3] = 0.7 + al() * 0.6; }
    const gg = new THREE.BufferGeometry(); gg.setAttribute('position', new THREE.BufferAttribute(pg, 3));
    this.pointsJet = new THREE.Points(gg, new THREE.PointsMaterial({ color: 0xd6ecff, size: 0.0045, transparent: true, opacity: 0.9, depthWrite: false }));
    this.pointsJet.frustumCulled = false; this.jet.add(this.pointsJet);
    this.rJet = R;
    // LiDAR RPLIDAR A1 sur le cadre haut (socle + tête) et points mesurés dans son plan de balayage
    const zg = P.z_gantry ?? P.cam_z + 0.004, noir = new THREE.MeshStandardMaterial({ color: 0x101113, roughness: 0.5, metalness: 0.3 });
    const socle = new THREE.Mesh(new THREE.BoxGeometry(0.098, 0.07, 0.024), noir); socle.position.set(0.17, 0, zg + 0.057); this.robot.add(socle);
    const tete = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.016, 24), noir); tete.rotation.x = Math.PI / 2; tete.position.set(0.17, 0, zg + 0.076);
    tete.castShadow = true; this.robot.add(tete);
    this.zLidar = zg + 0.08;
    const gl = new THREE.BufferGeometry(); gl.setAttribute('position', new THREE.BufferAttribute(new Float32Array(400 * 3), 3)); gl.setDrawRange(0, 0);
    this.pointsLidar = new THREE.Points(gl, new THREE.PointsMaterial({ color: 0xff5a46, size: 0.03, transparent: true, opacity: 0.95, depthWrite: false }));
    this.pointsLidar.frustumCulled = false; this.monde.add(this.pointsLidar);
    this.essais = new THREE.Group(); this.monde.add(this.essais); this.cleEssais = '';
  }

  majLidar(L) {
    const pts = (L && L.points) || [], a = this.pointsLidar.geometry.attributes.position, n = Math.min(pts.length, a.count);
    for (let i = 0; i < n; i++) a.setXYZ(i, pts[i][0], pts[i][1], this.zLidar);
    a.needsUpdate = true; this.pointsLidar.geometry.setDrawRange(0, n);
    const es = (L && L.essais) || [], cle = JSON.stringify(es);
    if (cle === this.cleEssais) return;
    this.cleEssais = cle; this.essais.clear();
    const mat = c => new THREE.MeshStandardMaterial({ color: c, roughness: 0.8 });
    for (const [type, x, y, psi] of es) {
      const g = new THREE.Group(); g.position.set(x, y, 0); g.rotation.z = psi;
      const boite = (lx, ly, lz, z, c) => { const b = new THREE.Mesh(new THREE.BoxGeometry(lx, ly, lz), mat(c)); b.position.z = z; b.castShadow = true; g.add(b); };
      if (type === 'personne') {
        boite(0.22, 0.34, 0.9, 0.45, 0x263359); boite(0.26, 0.42, 0.62, 1.2, 0xf28c14);
        const t = new THREE.Mesh(new THREE.SphereGeometry(0.11, 20, 14), mat(0xcc9e80)); t.position.z = 1.62; t.castShadow = true; g.add(t);
      } else boite(0.4, 0.5, 0.6, 0.3, 0x8c6133);
      this.essais.add(g);
    }
  }

  /* ---------------------------------------------------------------- contrôles et survol */
  installerControles() {
    const c = this.controles = new OrbitControls(this.camera, this.renderer.domElement);
    c.enableDamping = true; c.dampingFactor = 0.08; c.maxPolarAngle = Math.PI * 0.49; c.minDistance = 0.25; c.maxDistance = 30;
    c.addEventListener('start', () => { this.tween = null; if (this.mode === 'cinema') { this.modeCamera('orbite', false); } });
    const ray = new THREE.Raycaster(), ndc = new THREE.Vector2(), el = this.renderer.domElement;
    let bas = null, dernier = 0;
    const toucher = ev => {
      const r = el.getBoundingClientRect();
      ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
      ray.setFromCamera(ndc, this.camera);
      const h = ray.intersectObject(this.cibles, false)[0];
      return h ? this.plan.plants[h.instanceId][0] : null;
    };
    el.addEventListener('pointermove', ev => {
      const t = performance.now(); if (t - dernier < 30) return; dernier = t;
      const id = toucher(ev); el.style.cursor = id ? 'pointer' : '';
      this.rappels.survol && this.rappels.survol(id, ev.clientX, ev.clientY);
    });
    el.addEventListener('pointerleave', () => this.rappels.survol && this.rappels.survol(null));
    el.addEventListener('pointerdown', ev => { bas = [ev.clientX, ev.clientY]; });
    el.addEventListener('pointerup', ev => {
      if (!bas || Math.hypot(ev.clientX - bas[0], ev.clientY - bas[1]) > 5) return;
      const id = toucher(ev); if (id && this.rappels.clic) this.rappels.clic(id);
    });
  }

  vueInitiale() {
    this.camera.position.copy(V(-2.1, -2.5, 1.7));
    this.controles.target.copy(V(0.4, 0.55, 0.02));
    this.controles.update();
  }

  allerA(pos, cible, duree = 1.2) {
    this.tween = { t0: performance.now(), d: duree * 1000, p0: this.camera.position.clone(), p1: pos, c0: this.controles.target.clone(), c1: cible };
  }

  positionRobotMonde() {
    const p = this.affiche.pose || [-0.55, 0, 0];
    return V(p[0], p[1], 0.12);
  }

  modeCamera(mode, transition = true) {
    const ancien = this.mode; this.mode = mode; this.rappels.mode && this.rappels.mode(mode);
    const c = this.controles;
    c.enabled = mode !== 'embarquee' && mode !== 'cinema';
    c.enableRotate = mode !== 'dessus';
    if (ancien === 'embarquee' && mode !== 'embarquee') { this.camera.fov = 42; this.camera.updateProjectionMatrix(); }
    if (!transition) return;
    const r = this.positionRobotMonde();
    if (mode === 'orbite') this.allerA(V(-2.1, -2.5, 1.7), V(0.4, 0.55, 0.02));
    else if (mode === 'suivre') { const p = this.affiche.pose || [-0.55, 0, 0]; const yaw = p[2];
      this.allerA(V(p[0] - Math.cos(yaw) * 1.1 + Math.sin(yaw) * 0.7, p[1] - Math.sin(yaw) * 1.1 - Math.cos(yaw) * 0.7, 0.95), r.clone()); }
    else if (mode === 'dessus') this.allerA(V(1.05, 0.44, 4.6), V(1.05, 0.45, 0));
    else if (mode === 'cinema') { this.angleCine = Math.atan2(this.camera.position.z - r.z, this.camera.position.x - r.x); this.tween = null; }
    else if (mode === 'embarquee') { this.tween = null; const P = this.plan;
      this.camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(P.cam_hfov / 2) / P.cam_ratio)); this.camera.updateProjectionMatrix(); }
    this.rDernier = r;
  }

  focus(id) {
    const i = this.index.get(id); if (i === undefined) return;
    const [, x, y] = this.plan.plants[i];
    if (this.mode === 'cinema' || this.mode === 'embarquee') this.modeCamera('orbite', false);
    const dir = this.camera.position.clone().sub(this.controles.target).setY(0).normalize();
    const cible = V(x, y, 0.08);
    this.allerA(cible.clone().addScaledVector(dir, 0.75).add(new THREE.Vector3(0, 0.55, 0)), cible, 1.0);
  }

  selectionner(id) {
    this.selection = id;
    const i = id ? this.index.get(id) : undefined;
    this.sel.visible = i !== undefined;
    if (i !== undefined) { const [, x, y] = this.plan.plants[i]; this.sel.position.set(x, y, 0); }
  }

  calques(nom, etat) {
    this.calquesEtat[nom] = etat;
    this.traj.visible = this.calquesEtat.trajectoire; this.route.visible = this.calquesEtat.route;
    this.champCam.visible = this.calquesEtat.champCamera; this.portee.visible = this.calquesEtat.portee;
  }

  definirQualite(q) { this.qualite = q; localStorage.setItem('pr0_qualite', q); this.renderer.setPixelRatio(Math.min(devicePixelRatio, q === 'haute' ? 2 : 1)); this.redimensionner(); }

  /* ---------------------------------------------------------------- données en direct */
  maj(e) {
    if (e.pose) this.cible.pose = e.pose;
    if (e.joints) Object.assign(this.cible.joints, e.joints);
    if (e.outil) this.outil = e.outil;
    if (e.trajet && e.trajet.length) {
      const a = this.traj.geometry.attributes.position;
      for (const [x, y] of e.trajet) { if (this.nTraj >= a.count) break; a.setXYZ(this.nTraj++, x, y, 0.005); }
      a.needsUpdate = true; this.traj.geometry.setDrawRange(0, this.nTraj);
    }
    this.au = !!e.au;
    if (e.lidar && this.pointsLidar) this.majLidar(e.lidar);
  }

  majCarte(carte, traites) {
    this.carte = carte; this.traites = traites;
    const m4 = new THREE.Matrix4(); let nm = 0, nd = 0, nt = 0;
    this.marqueurs = [];
    for (const [id, c] of carte) {
      const i = this.index.get(id); if (i === undefined) continue;
      const [, x, y] = this.plan.plants[i];
      if (c.classe === 'malade') this.marqueurs.push([this.mMalade, nm++, x, y, i]);
      else if (c.classe === 'debut') this.marqueurs.push([this.mDebut, nd++, x, y, i]);
    }
    for (const id of traites) {
      const i = this.index.get(id); if (i === undefined) continue;
      const [, x, y] = this.plan.plants[i];
      m4.makeTranslation(x, y, 0.0035); this.mTrace.setMatrixAt(nt, m4);
      m4.makeTranslation(x, y, 0.004); this.mTraite.setMatrixAt(nt++, m4);
    }
    this.mMalade.count = nm; this.mDebut.count = nd; this.mTraite.count = nt; this.mTrace.count = nt;
    this.mTraite.instanceMatrix.needsUpdate = true; this.mTrace.instanceMatrix.needsUpdate = true;
    this.colorerPlantes();
  }

  /* Vérité terrain (fin de mission) : anneau jaune au sol autour de chaque rosette réellement atteinte
     (plein = malade, fin = début d'infection), à comparer aux anneaux bleus des traitements. */
  definirVerite(v) {
    this.verite = v; this.colorerPlantes();
    if (this.mVerite) { this.monde.remove(this.mVerite, this.mVeriteD); }
    const ids = this.plan.plants.filter(([id]) => v[id] === 'malade' || v[id] === 'debut');
    const mat = new THREE.MeshBasicMaterial({ color: 0xf5d547, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide });
    this.mVerite = new THREE.InstancedMesh(new THREE.RingGeometry(0.088, 0.104, 48), mat, ids.length);
    this.mVeriteD = new THREE.InstancedMesh(new THREE.RingGeometry(0.092, 0.099, 48), mat, ids.length);
    let a = 0, b = 0; const m4 = new THREE.Matrix4();
    for (const [id, x, y] of ids) {
      m4.makeTranslation(x, y, 0.005);
      if (v[id] === 'malade') this.mVerite.setMatrixAt(a++, m4); else this.mVeriteD.setMatrixAt(b++, m4);
    }
    this.mVerite.count = a; this.mVeriteD.count = b;
    for (const mm of [this.mVerite, this.mVeriteD]) { mm.renderOrder = 2; mm.frustumCulled = false; this.monde.add(mm); }
  }

  colorerPlantes() {
    const c = new THREE.Color();
    for (const [id, [im, j]] of this.instPlant) {
      const e = this.verite ? this.verite[id] : null;
      if (e === 'malade') c.setRGB(1.7, 1.35, 0.35); else if (e === 'debut') c.setRGB(1.25, 0.95, 0.62); else c.setRGB(1, 1, 1);
      im.setColorAt(j, c);
    }
    for (const im of this.maillagesPlantes) im.instanceColor.needsUpdate = true;
  }

  /* ---------------------------------------------------------------- boucle de rendu */
  boucle() {
    const dt = Math.min(0.1, this.horloge.getDelta()), t = this.horloge.elapsedTime;
    const k = 1 - Math.exp(-dt * 10);
    // pose du rover lissée
    if (this.cible.pose) {
      if (!this.affiche.pose) this.affiche.pose = this.cible.pose.slice();
      const a = this.affiche.pose, b = this.cible.pose;
      a[0] += (b[0] - a[0]) * k; a[1] += (b[1] - a[1]) * k; a[2] += angleNorm(b[2] - a[2]) * k;
      this.robot.position.set(a[0], a[1], 0.003); this.robot.rotation.z = a[2];
    }
    for (const [nom, q] of Object.entries(this.cible.joints)) {
      const art = this.articulations[nom]; if (!art) continue;
      const v = this.affiche.joints[nom] === undefined ? q : this.affiche.joints[nom] + (q - this.affiche.joints[nom]) * k;
      this.affiche.joints[nom] = v;
      if (art.type === 'prismatic') art.g.position.copy(art.origine).addScaledVector(art.axe, v);
      else art.g.quaternion.setFromAxisAngle(art.axe, v);
    }
    // portique, cible et jet dans le repère robot
    const gx = this.affiche.joints.joint_gantry_x || 0, gy = this.affiche.joints.joint_carriage_y || 0;
    if (this.outil.cible_x !== undefined) this.reticule.position.set(this.outil.cible_x, this.outil.cible_y, 0);
    this.jet.position.set(gx, gy, this.plan.z_buse);
    this.jet.visible = !!this.outil.pompe;
    if (this.jet.visible) {
      const pa = this.pointsJet.geometry.attributes.position, G = this.gouttes, H = this.plan.distance_jet, R = this.rJet;
      for (let i = 0; i < pa.count; i++) {
        let ph = (G[i * 4] + t * 2.2 * G[i * 4 + 3]) % 1;
        pa.setXYZ(i, Math.cos(G[i * 4 + 1]) * G[i * 4 + 2] * R * ph, Math.sin(G[i * 4 + 1]) * G[i * 4 + 2] * R * ph, -H * ph);
      }
      pa.needsUpdate = true;
    }
    // marqueurs flottants (rotation lente, léger battement)
    if (this.marqueurs) {
      const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), z = new THREE.Vector3(0, 0, 1), s = new THREE.Vector3(1, 1, 1);
      for (const [mm, j, x, y, i] of this.marqueurs) {
        q.setFromAxisAngle(z, t * 1.4 + i);
        m4.compose(new THREE.Vector3(x, y, 0.2 * this.echelles[i] + 0.06 + Math.sin(t * 2 + i) * 0.008), q, s); mm.setMatrixAt(j, m4);
      }
      this.mMalade.instanceMatrix.needsUpdate = true; this.mDebut.instanceMatrix.needsUpdate = true;
    }
    if (this.sel.visible) { const p = 1 + Math.sin(t * 4) * 0.08; this.selTore.scale.set(p, p, 1); }
    if (this.ecranStation) this.ecranStation.material.emissiveIntensity = 1.3 + Math.sin(t * 2) * 0.3;
    // caméra
    const r = this.positionRobotMonde();
    if (this.tween) {
      const u = Math.min(1, (performance.now() - this.tween.t0) / this.tween.d), e = lisse(u);
      this.camera.position.lerpVectors(this.tween.p0, this.tween.p1, e);
      this.controles.target.lerpVectors(this.tween.c0, this.tween.c1, e);
      if (u >= 1) this.tween = null;
    } else if (this.mode === 'suivre' && this.rDernier) {
      const d = r.clone().sub(this.rDernier); this.camera.position.add(d); this.controles.target.add(d);
    } else if (this.mode === 'cinema') {
      this.angleCine += dt * 0.16;
      const rad = 1.35 + Math.sin(t * 0.21) * 0.35, h = 0.55 + Math.sin(t * 0.13) * 0.3;
      this.camera.position.lerp(new THREE.Vector3(r.x + Math.cos(this.angleCine) * rad, h, r.z + Math.sin(this.angleCine) * rad), 1 - Math.exp(-dt * 2));
      this.controles.target.lerp(r, 1 - Math.exp(-dt * 3));
    }
    this.rDernier = r;
    if (this.mode === 'embarquee' && this.affiche.pose) {
      const P = this.plan, [x, y, yaw] = this.affiche.pose, p = Math.PI / 2 + P.cam_inclinaison;
      // même champ horizontal que la SC0874 réelle, quel que soit le format du panneau (sinon le cadre déborde sur les rails)
      const fov = THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(P.cam_hfov / 2) / Math.max(this.camera.aspect, P.cam_ratio)));
      if (Math.abs(this.camera.fov - fov) > 0.01) { this.camera.fov = fov; this.camera.updateProjectionMatrix(); }
      const cam = new THREE.Vector3(x + Math.cos(yaw) * P.cam_x, y + Math.sin(yaw) * P.cam_x, P.cam_z);
      const f = new THREE.Vector3(Math.cos(p) * Math.cos(yaw), Math.cos(p) * Math.sin(yaw), -Math.sin(p));
      const up = new THREE.Vector3(Math.sin(p) * Math.cos(yaw), Math.sin(p) * Math.sin(yaw), Math.cos(p));
      this.camera.position.copy(V(cam.x, cam.y, cam.z));
      this.camera.up.copy(V(up.x, up.y, up.z));
      this.camera.lookAt(V(cam.x + f.x, cam.y + f.y, cam.z + f.z));
      this.champCam.visible = false;
    } else {
      this.camera.up.set(0, 1, 0);
      this.champCam.visible = this.calquesEtat.champCamera;
      this.controles.update();
    }
    if (this.qualite === 'haute') this.composer.render(); else this.renderer.render(this.scene, this.camera);
  }

  redimensionner() {
    const w = this.hote.clientWidth, h = this.hote.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.composer.setPixelRatio(this.renderer.getPixelRatio());
    this.composer.setSize(w, h);
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
  }
}
