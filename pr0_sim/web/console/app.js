/* PR0 · Centre de commande — application (module ES). */
import { Jumeau } from './jumeau3d.js';

const $ = id => document.getElementById(id);
const NS = 'http://www.w3.org/2000/svg';
const el = (tag, attrs = {}, parent) => { const e = document.createElementNS(NS, tag); for (const k in attrs) e.setAttribute(k, attrs[k]); if (parent) parent.appendChild(e); return e; };
const html = (s) => { const t = document.createElement('template'); t.innerHTML = s.trim(); return t.content.firstElementChild; };
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const fmtT = s => { if (s == null || isNaN(s)) return '—'; s = Math.max(0, s); const m = Math.floor(s / 60); return `${m}:${String(Math.floor(s % 60)).padStart(2, '0')}`; };
const nf = (v, d = 0) => v == null || isNaN(v) ? '—' : Number(v).toLocaleString('fr-FR', { minimumFractionDigits: d, maximumFractionDigits: d });
const nomPlant = id => id.replace(/^r(\d+)_p(\d+)$/, (_, r, p) => `Rang ${+r + 1} · plant ${+p + 1}`);

const PHASES = { attente: 'En attente', rang: 'Suivi de rang', analyse: 'Analyse caméra', traitement: 'Pulvérisation', pivot: 'Pivot sur place',
  tourniere: 'Tournière', sortie: 'Sortie de passe', terminee: 'Mission terminée', pause: 'En pause', arret_urgence: "Arrêt d'urgence",
  attente_rtk: 'Attente du RTK fixé', retour: 'Retour à la station', station: 'À la station', obstacle: 'Obstacle : arrêt' };
const DETAILS = { attente: 'Le rover attend l\'ordre de lancement à la station.', rang: 'Poursuite pure sur l\'axe de la passe, braquage ≤ 10°.',
  analyse: 'Robot immobile : la vision consolide ses mesures sur la grille 3 × 3.', traitement: 'Portique CoreXY en visée, pompe en impulsion de 3 mL.',
  pivot: 'Rotation sur place autour de l\'essieu moteur, sans ripage.', tourniere: 'Demi-tour hors des plants, décalage de 450 mm.',
  sortie: 'Balayage du dernier arrêt puis sortie de la parcelle.', terminee: 'Parcelle couverte : bilan disponible.', pause: 'Robot arrêté. Reprendre, rentrer ou piloter à la main.',
  arret_urgence: 'Moteurs et pompe coupés. Réarmer puis reprendre.', attente_rtk: 'Pas de traitement sans position centimétrique : reprise automatique au retour du RTK.',
  retour: 'Sortie par l\'avant puis trajet en enjambant les rangs.', station: 'Rover à quai : remplissage possible.',
  obstacle: 'Le LiDAR voit un obstacle sur la trajectoire : reprise automatique 1 s après que la voie est libre.' };
const CLASSES = { malade: 'Malade', debut: "Début d'infection", saine: 'Sain', inconnu: 'En cours d\'analyse' };
const LIBRES = ['attente', 'station', 'terminee', 'pause'];

const S = { session: null, plan: null, carte: new Map(), traites: new Map(), jets: [], evts: [], telem: [], trajet: [], mission: {}, outil: {}, pilote: {}, rtk: {},
  pose: null, au: false, t: 0, selection: null, vue: '3d', filtre: 'tout', bas: 'journal', ws: null, rtt: null, dernierMsg: 0, bilanVu: null };
let jumeau = null;

/* ================================================================== API */
async function api(url, corps) {
  const opt = corps === undefined ? {} : { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-PR0': '1' }, body: JSON.stringify(corps) };
  const r = await fetch(url, opt);
  if (r.status === 401) { location.href = '/connexion'; throw new Error('session expirée'); }
  let d = null; try { d = await r.json(); } catch (e) {}
  if (!r.ok) throw new Error((d && d.erreur) || `erreur ${r.status}`);
  return d;
}
function toast(txt, type = '') {
  const t = html(`<div class="toast ${type}"><svg class="ico"><use href="#g-${type === 'ko' || type === 'alerte' ? 'alerte' : 'succes'}"/></svg><span>${esc(txt)}</span></div>`);
  document.body.appendChild(t); setTimeout(() => t.remove(), 3800);
}
const peutCommander = () => S.session && ['admin', 'operateur'].includes(S.session.role);

/* ================================================================== liaison temps réel */
function connecter() {
  const ws = S.ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onmessage = ev => {
    const d = JSON.parse(ev.data);
    if (d.type === 'etat') { S.dernierMsg = performance.now(); recevoir(d); }
    else if (d.type === 'pong') S.rtt = performance.now() - d.id;
    else if (d.type === 'refus') toast(d.texte, 'alerte');
  };
  ws.onclose = ev => { if (ev.code === 4001) { location.href = '/connexion'; return; } setTimeout(connecter, 1500); };
}
function envoyer(d) { if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify(d)); }
setInterval(() => envoyer({ action: 'ping', id: performance.now() }), 2000);
// signe de vie vers le rover (5 fois par seconde) : sans lui pendant 0,5 s, le rover s'arrête (perte de liaison).
// Minuterie dans un Worker : contrairement à setInterval, elle n'est pas ralentie quand l'onglet passe en arrière-plan.
try {
  const w = new Worker(URL.createObjectURL(new Blob(['setInterval(() => postMessage(0), 200)'], { type: 'text/javascript' })));
  w.onmessage = () => { if (peutCommander()) envoyer({ action: 'vie' }); };
} catch (e) { setInterval(() => { if (peutCommander()) envoyer({ action: 'vie' }); }, 200); }
setInterval(majLiaison, 500);
function majLiaison() {
  const p = $('p-lien'), age = performance.now() - S.dernierMsg;
  const ok = S.ws && S.ws.readyState === 1 && age < 1500;
  p.className = 'puce ' + (ok ? 'ok' : 'ko');
  p.querySelector('span').textContent = ok ? `Liaison ${S.rtt != null ? Math.round(S.rtt) + ' ms' : 'OK'}` : 'Liaison perdue';
}

/* ================================================================== réception de l'état */
function recevoir(d) {
  S.t = d.t; S.mission = d.mission || {}; S.outil = d.outil || {}; S.pilote = d.pilote || {}; S.rtk = d.rtk || {}; S.au = d.au; S.pose = d.pose; S.rtf = d.rtf; S.vitesse = d.vitesse;
  if (d.carte) { S.carte = new Map(d.carte.map(([id, classe, score, n, jaune, rouge]) => [id, { id, classe, score, n, jaune, rouge }])); }
  if (d.jets.length) { S.jets.push(...d.jets); for (const j of d.jets) S.traites.set(j.id, j); }
  if (d.evt.length) { S.evts.push(...d.evt); ajouterJournal(d.evt); for (const e of d.evt) if (e.niveau === 'alerte') toast(e.texte, 'alerte'); }
  if (d.telem.length) { S.telem.push(...d.telem); if (S.telem.length > 4000) S.telem.splice(0, S.telem.length - 4000); }
  if (jumeau) jumeau.maj(d);
  if (d.trajet.length) { S.trajet.push(...d.trajet); carte2d.trajet(); }
  if (d.carte || d.jets.length) { majCarte(); if (jumeau) jumeau.majCarte(S.carte, new Set(S.traites.keys())); }
  if (d.milieu) S.milieu = d.milieu;
  if (d.lidar) S.lidar = d.lidar;
  if (d.histo_milieu) { S.histoMilieu = d.histo_milieu; S.grapheMilieu = 0; }
  majBarre(); majCommande(); majRobot(); majFrise(); majMilieu();
  if (S.selection) majInspecteur(false);
  if (S.mission.phase === 'terminee' && S.bilanVu !== S.mission.debut_s && S.mission.duree_s) { S.bilanVu = S.mission.debut_s; setTimeout(ouvrirDernierBilan, 2500); }
}

/* ================================================================== barre supérieure */
function majBarre() {
  const m = S.mission, ph = S.au ? 'arret_urgence' : (m.phase || 'attente');
  $('phase-txt').textContent = PHASES[ph] || ph;
  $('phase').className = 'phase ' + (ph === 'arret_urgence' ? 'danger' : ph === 'terminee' ? 'fin' : ['pause', 'attente_rtk', 'obstacle'].includes(ph) ? 'pause' : ['attente', 'station'].includes(ph) ? 'repos' : '');
  const t = m.debut_s != null ? (m.duree_s != null && ph === 'terminee' ? m.duree_s : S.t - m.debut_s) : null;
  $('m-temps').textContent = fmtT(t); $('m-sim').textContent = fmtT(S.t);
  $('m-rtf').textContent = S.rtf != null ? `× ${nf(S.rtf, 2)}` : '—';
  $('m-pose').textContent = S.pose ? `${nf(S.pose[0], 3)} ; ${nf(S.pose[1], 3)} m · ${nf(S.pose[2] * 180 / Math.PI, 1)}°` : '—';
  const L = S.lidar || {}, pl = $('p-lidar');
  const zl = L.muet ? null : ['avant', 'arriere', 'pivot'].find(z => L[z]);
  pl.title = zl ? `Obstacle ${{ avant: 'devant le robot', arriere: 'derrière le robot', pivot: 'dans la zone de rotation' }[zl]} : mouvement bloqué` : 'LiDAR RPLIDAR A1 : zones de sécurité avant, arrière et pivot';
  pl.className = 'puce ' + (L.muet || L.muet === undefined ? 'ko' : zl ? 'warn' : 'ok');
  pl.querySelector('span').textContent = L.muet || L.muet === undefined ? 'LiDAR muet' : zl ? (L['d_' + zl] != null ? `Obstacle ${nf(L['d_' + zl] * 100, 0)} cm` : 'Obstacle') : 'LiDAR';
  const r = S.rtk, pr = $('p-rtk');
  const mode = r.mode || 'fixe';
  pr.className = 'puce ' + (mode === 'fixe' ? 'ok' : mode === 'flottant' ? 'warn' : 'ko');
  pr.querySelector('span').textContent = mode === 'fixe' ? `RTK fixe · σ ${nf(r.sigma_mm, 0)} mm` : mode === 'flottant' ? `RTK flottant · σ ${nf(r.sigma_mm, 0)} mm` : 'RTK perdu';
  $('bandeau-au').classList.toggle('cache', !S.au);
  $('rearmer').disabled = !peutCommander();
  document.querySelectorAll('#o-obst button').forEach(b => b.onclick = () => envoyer(b.dataset.o === 'retirer' ? { action: 'obstacle', op: 'retirer' } : { action: 'obstacle', type: b.dataset.o }));
document.querySelectorAll('#o-rtk button').forEach(b => b.classList.toggle('actif', b.dataset.r === mode));
}

/* ================================================================== commande */
function majCommande() {
  const m = S.mission, ph = m.phase || 'attente', op = peutCommander();
  $('c-etat').innerHTML = `<span class="sym"><svg style="width:14px;height:14px"><use href="#${S.au ? 'g-alerte' : ph === 'terminee' ? 'g-succes' : 'g-info'}"/></svg></span>${esc(PHASES[S.au ? 'arret_urgence' : ph] || ph)}`;
  $('c-detail').textContent = DETAILS[S.au ? 'arret_urgence' : ph] || '';
  const libre = LIBRES.includes(ph) || ph === 'arret_urgence';
  const lancer = $('b-lancer');
  lancer.disabled = !op || S.au || !['attente', 'station', 'terminee'].includes(ph);
  lancer.lastChild.textContent = ph === 'terminee' ? 'Relancer' : ph === 'station' && (m.passes_faites || []).length ? 'Reprendre' : 'Lancer';
  const bp = $('b-pause');
  const enPause = m.pause || ph === 'pause' || ph === 'arret_urgence';
  bp.innerHTML = enPause ? '<svg><use href="#g-play"/></svg>Reprendre' : '<svg><use href="#g-pause"/></svg>Pause';
  bp.disabled = !op || (enPause ? S.au : ['attente', 'station', 'terminee'].includes(ph));
  $('b-retour').disabled = !op || ['station', 'retour'].includes(ph) || m.retour;
  $('b-teleop').disabled = !op || S.au || !libre;
  $('b-remplir').disabled = !op || ph !== 'station';
  document.querySelectorAll('#o-rtk button, #o-obst button').forEach(b => b.disabled = !op);
  $('lecture-seule').classList.toggle('cache', op);
  $('c-mode').textContent = m.file_manuelle ? `${m.file_manuelle} traitement(s) manuel(s) en file` : (m.rtk_ok === false ? 'sécurité RTK' : 'autonome');
  const cuve = S.outil.cuve_ml ?? m.cuve_ml;
  if (cuve != null) { $('k-cuve').innerHTML = `${nf(cuve)} <small>mL</small>`; $('j-cuve').style.width = (100 * cuve / S.plan.cuve_ml) + '%'; }
  $('k-passe').innerHTML = `${m.passe || 0} <small>/ ${m.nb_passes || 3} passes</small>`;
  $('k-arret').textContent = m.arret ? `arrêt ${m.arret} / ${m.nb_arrets} sur la passe en cours` : ph === 'terminee' ? 'parcelle couverte' : '—';
  if (!libre && !$('teleop').classList.contains('cache')) fermerTeleop();
}
$('b-lancer').onclick = () => envoyer({ action: 'mission', op: 'demarrer' });
$('b-pause').onclick = () => envoyer({ action: 'mission', op: (S.mission.pause || ['pause', 'arret_urgence'].includes(S.mission.phase)) ? 'reprendre' : 'pause' });
$('b-retour').onclick = () => envoyer({ action: 'mission', op: 'retour_station' });
$('b-remplir').onclick = () => envoyer({ action: 'mission', op: 'remplir' });
document.querySelectorAll('#o-rtk button').forEach(b => b.onclick = () => envoyer({ action: 'rtk', mode: b.dataset.r }));
function arretUrgence() { envoyer({ action: 'au', etat: true }); }
$('au').onclick = arretUrgence;
$('rearmer').onclick = () => envoyer({ action: 'au', etat: false });
document.addEventListener('keydown', ev => {
  if (ev.code === 'Space' && !['INPUT', 'TEXTAREA', 'SELECT', 'BUTTON'].includes(document.activeElement.tagName)) { ev.preventDefault(); arretUrgence(); }
  if (ev.key === 'Escape') { fermerInspecteur(); document.querySelectorAll('.voile').forEach(v => v.remove()); }
});

/* ================================================================== indicateurs et carte */
function majCarte() {
  let vus = 0, mal = 0, deb = 0;
  for (const c of S.carte.values()) { if (c.classe !== 'inconnu') vus++; if (c.classe === 'malade') mal++; else if (c.classe === 'debut') deb++; }
  const n = S.plan.plants.length, foyers = mal + deb;
  $('k-vus').innerHTML = `${vus} <small>/ ${n}</small>`; $('j-vus').style.width = (100 * vus / n) + '%';
  $('k-foyers').textContent = foyers; $('k-malades').textContent = mal; $('k-debuts').textContent = deb;
  const nt = [...S.traites.keys()].filter(i => { const c = S.carte.get(i); return c && (c.classe === 'malade' || c.classe === 'debut'); }).length;
  $('k-traites').innerHTML = `${S.traites.size} <small>· ${nt} / ${foyers} foyers couverts</small>`;
  $('j-traites').style.width = (foyers ? 100 * nt / foyers : 0) + '%';
  $('n-foyers').textContent = foyers ? `(${foyers})` : '';
  carte2d.majPlants();
  pression.calculer();
  remplirFoyers();
}

function remplirFoyers() {
  if (S.bas !== 'foyers') return;
  const l = [...S.carte.values()].filter(c => c.classe === 'malade' || c.classe === 'debut').sort((a, b) => b.score - a.score);
  $('foyers-vide').classList.toggle('cache', l.length > 0);
  $('t-foyers').innerHTML = l.map(c => { const t = S.traites.get(c.id);
    return `<tr data-id="${c.id}" class="${S.selection === c.id ? 'sel' : ''}"><td>${nomPlant(c.id)}</td><td><span class="sym"><svg><use href="#i-${c.classe}"/></svg>${CLASSES[c.classe]}</span></td>` +
      `<td class="num">${nf(c.score, 2)}</td><td class="num">${c.n}</td><td>${t ? `<span class="sym"><svg><use href="#i-traite"/></svg>${fmtT(t.t)}</span>` : '<span style="color:var(--text-faible)">à traiter</span>'}</td></tr>`; }).join('');
}
$('t-foyers').onclick = ev => { const tr = ev.target.closest('tr'); if (tr) selectionner(tr.dataset.id, true); };

/* ---------------------------------------------------------------- carte 2D (SVG zoomable) + pression */
const carte2d = {
  init() {
    const P = S.plan, svg = $('plan2d'); svg.innerHTML = '';
    this.vb = [-1.15, -1.55, 4.75, 2.9];       // x, -y haut, largeur, hauteur (m) ; y inversé à l'affichage
    const g = this.g = el('g', { transform: 'scale(1,-1)' }, svg);
    const xa = P.x0 - 0.06, xb = P.x0 + (P.nb_plants - 1) * P.pas + 0.06, ya = P.y0 - 0.075, yb = P.y0 + (P.nb_rangs - 1) * P.inter_rang + 0.075;
    el('rect', { x: -1.45, y: -0.62, width: 5.3, height: 2.14, fill: '#120f0b', stroke: '#2a2219', 'stroke-width': 0.012, rx: 0.03 }, g);
    el('rect', { x: xa, y: ya, width: xb - xa, height: yb - ya, rx: 0.025, fill: '#1a140e', stroke: '#2f251a', 'stroke-width': 0.006 }, g);
    this.imgPression = el('image', { x: -1.45, y: -0.62, width: 5.3, height: 2.14, preserveAspectRatio: 'none', opacity: 0, style: 'image-rendering:auto' }, g);
    P.passes.forEach((yc, k) => {
      el('rect', { x: xa + 0.01, y: yc - 0.215, width: xb - xa - 0.02, height: 0.43, rx: 0.02, fill: 'none', stroke: '#24332b', 'stroke-dasharray': '0.025 0.02', 'stroke-width': 0.004 }, g);
      const t = el('text', { x: xb + 0.05, y: -yc + 0.012, class: 'axe', transform: 'scale(1,-1)', style: 'font-size:0.042px' }, g); t.textContent = `passe ${k + 1}`;
    });
    for (let r = 0; r < P.nb_rangs; r++) {
      const y = P.y0 + r * P.inter_rang;
      el('line', { x1: xa + 0.02, x2: xb - 0.02, y1: y, y2: y, stroke: '#211b13', 'stroke-width': 0.004 }, g);
      const t = el('text', { x: xa - 0.03, y: -y + 0.013, 'text-anchor': 'end', class: 'axe', transform: 'scale(1,-1)', style: 'font-size:0.04px' }, g); t.textContent = `R${r + 1}`;
    }
    el('rect', { x: -1.09, y: -0.4, width: 0.95, height: 0.8, rx: 0.02, fill: '#151b18', stroke: '#2a3730', 'stroke-width': 0.005 }, g);
    for (const s of [-1, 1]) for (let i = 0; i < 5; i++) el('rect', { x: -0.955 + 0.15 * i, y: s * 0.37 - 0.015, width: 0.07, height: 0.03, fill: '#6b5714' }, g);
    el('rect', { x: -1.24, y: -0.11, width: 0.12, height: 0.22, rx: 0.01, fill: '#1f2724', stroke: '#3a4a42', 'stroke-width': 0.005 }, g);
    const ts = el('text', { x: -0.62, y: 0.3, 'text-anchor': 'middle', class: 'axe', transform: 'scale(1,-1)', style: 'font-size:0.045px' }, g); ts.textContent = 'station de recharge';
    // route prévue et trajectoire
    const xs = P.x0 - P.x_sortie, xe = P.x0 + (P.nb_plants - 1) * P.pas + P.x_sortie, pts = [[P.station[0], P.station[1]]];
    P.passes.forEach((y, k) => { const [a, b] = k % 2 ? [xe, xs] : [xs, xe]; pts.push([a, y], [b, y]); });
    el('polyline', { points: pts.map(p => p.join(',')).join(' '), fill: 'none', stroke: '#7fd49a', 'stroke-opacity': 0.35, 'stroke-width': 0.006, 'stroke-dasharray': '0.03 0.025' }, g);
    this.traj = el('polyline', { fill: 'none', stroke: '#e8efe9', 'stroke-opacity': 0.5, 'stroke-width': 0.008, 'stroke-linejoin': 'round' }, g);
    // plants
    this.p = new Map();
    const gp = el('g', {}, g);
    for (const [id, x, y] of P.plants) {
      const pg = el('g', { transform: `translate(${x},${y})`, 'data-id': id }, gp);
      el('circle', { r: 0.033, fill: 'transparent' }, pg);
      const u = el('use', { href: '#i-nonvu', x: -0.022, y: -0.022, width: 0.044, height: 0.044 }, pg);
      const ring = el('use', { href: '#i-traite', x: -0.033, y: -0.033, width: 0.066, height: 0.066, visibility: 'hidden' }, pg);
      this.p.set(id, { u, ring, classe: null });
    }
    gp.addEventListener('mousemove', ev => { const g = ev.target.closest('[data-id]'); if (g) survol(g.dataset.id, ev.clientX, ev.clientY); });
    gp.addEventListener('mouseleave', () => survol(null));
    gp.addEventListener('click', ev => { const g = ev.target.closest('[data-id]'); if (g && !this.glisse) selectionner(g.dataset.id, false); });
    // rover
    const R = this.robot = el('g', { visibility: 'hidden' }, g);
    el('rect', { x: -0.255, y: -0.25, width: 0.51, height: 0.5, rx: 0.035, fill: 'rgba(233,239,235,.07)', stroke: '#e8efe9', 'stroke-width': 0.007 }, R);
    for (const [wx, wy] of [[0.175, 0.225], [0.175, -0.225], [-0.175, 0.225], [-0.175, -0.225]])
      el('rect', { x: wx - 0.06, y: wy - 0.015, width: 0.12, height: 0.03, rx: 0.01, fill: '#0b0f0d', stroke: '#e8efe9', 'stroke-width': 0.005 }, R);
    el('rect', { x: -P.course_x, y: -P.course_y, width: 2 * P.course_x, height: 2 * P.course_y, fill: 'rgba(51,140,237,.08)', stroke: '#338ced', 'stroke-dasharray': '0.015 0.01', 'stroke-width': 0.005 }, R);
    el('path', { d: 'M0.255 0 l-0.045 -0.03 v0.06 z', fill: '#e8efe9' }, R);
    // LiDAR : zone de sécurité avant (longueur selon la vitesse) et points mesurés
    this.zone = el('rect', { x: 0.24, y: -0.30, width: 0.40, height: 0.60, rx: 0.02, fill: 'rgba(240,180,60,.06)', stroke: '#f0b43c', 'stroke-opacity': 0.55, 'stroke-dasharray': '0.02 0.015', 'stroke-width': 0.005 }, R);
    el('circle', { cx: 0.17, cy: 0, r: 0.035, fill: '#0b0f0d', stroke: '#e8efe9', 'stroke-width': 0.005 }, R);
    this.scan = el('path', { fill: 'none', stroke: '#ff6b5a', 'stroke-width': 0.022, 'stroke-linecap': 'round', opacity: 0.9 }, g);
    this.buse = el('circle', { r: 0.016, fill: '#338ced', stroke: '#0b0f0d', 'stroke-width': 0.005 }, R);
    this.sel = el('circle', { r: 0.075, fill: 'none', stroke: '#7fd49a', 'stroke-width': 0.008, visibility: 'hidden' }, g);
    this.appliquerVB();
    // zoom (molette) et déplacement (glisser)
    svg.addEventListener('wheel', ev => { ev.preventDefault(); const k = ev.deltaY > 0 ? 1.12 : 1 / 1.12; const r = svg.getBoundingClientRect();
      const fx = (ev.clientX - r.left) / r.width, fy = (ev.clientY - r.top) / r.height; const [x, y, w, h] = this.vb;
      const nw = Math.min(12, Math.max(0.5, w * k)), nh = nw * h / w; this.vb = [x + (w - nw) * fx, y + (h - nh) * fy, nw, nh]; this.appliquerVB(); }, { passive: false });
    let d0 = null;
    svg.addEventListener('pointerdown', ev => { d0 = [ev.clientX, ev.clientY, ...this.vb]; this.glisse = false; });
    window.addEventListener('pointermove', ev => { if (!d0) return; const r = svg.getBoundingClientRect(); const dx = ev.clientX - d0[0], dy = ev.clientY - d0[1];
      if (Math.hypot(dx, dy) > 4) { this.glisse = true; svg.classList.add('glisse'); }
      if (this.glisse) { const s = d0[4] / r.width; this.vb = [d0[2] - dx * s, d0[3] - dy * s, d0[4], d0[5]]; this.appliquerVB(); } });
    window.addEventListener('pointerup', () => { d0 = null; svg.classList.remove('glisse'); setTimeout(() => this.glisse = false, 0); });
    new ResizeObserver(() => this.appliquerVB()).observe(svg);
  },
  appliquerVB() {
    const svg = $('plan2d'), r = svg.getBoundingClientRect(); if (!r.width) return;
    let [x, y, w, h] = this.vb; const ar = r.width / r.height;
    if (w / h > ar) { const nh = w / ar; y -= (nh - h) / 2; h = nh; } else { const nw = h * ar; x -= (nw - w) / 2; w = nw; }
    this.vb = [x, y, w, h];
    svg.setAttribute('viewBox', `${x} ${y} ${w} ${h}`);
  },
  majPlants() {
    if (!this.p) return;
    for (const [id, p] of this.p) {
      const c = S.carte.get(id), cl = c ? c.classe : null;
      const sym = !cl ? '#i-nonvu' : `#i-${cl}`;
      if (p.classe !== sym) { p.u.setAttribute('href', sym); p.classe = sym; }
      p.ring.setAttribute('visibility', S.traites.has(id) ? 'visible' : 'hidden');
    }
  },
  trajet() { if (this.traj) this.traj.setAttribute('points', S.trajet.map(p => `${p[0].toFixed(3)},${p[1].toFixed(3)}`).join(' ')); },
  robotMaj() {
    if (!this.robot || !S.pose) return;
    this.robot.setAttribute('visibility', 'visible');
    this.robot.setAttribute('transform', `translate(${S.pose[0]},${S.pose[1]}) rotate(${S.pose[2] * 180 / Math.PI})`);
    if (S.outil.x != null) { this.buse.setAttribute('cx', S.outil.x); this.buse.setAttribute('cy', S.outil.y); }
    const L = S.lidar || {};
    this.scan.setAttribute('d', (L.points || []).map(p => `M${p[0]} ${p[1]}h0`).join(''));
    const v = Math.max(0, S.vitesse || 0), bloque = !!L.avant && !L.muet;
    this.zone.setAttribute('width', (0.30 + 0.6 * v).toFixed(3));
    this.zone.setAttribute('fill', bloque ? 'rgba(255,90,70,.18)' : 'rgba(240,180,60,.06)');
    this.zone.setAttribute('stroke', bloque ? '#ff5a46' : '#f0b43c');
  },
  selectionner(id) {
    const p = id && S.plan.plants.find(q => q[0] === id);
    this.sel.setAttribute('visibility', p ? 'visible' : 'hidden');
    if (p) { this.sel.setAttribute('cx', p[1]); this.sel.setAttribute('cy', p[2]); }
  },
};

/* Pression de maladie : densité de noyau (σ = 0,15 m) des foyers détectés, malade = 1, début = 0,6.
   Rampe séquentielle à une seule teinte (rouge), transparente au faible niveau. */
const pression = {
  dernier: 0,
  calculer(force = false) {
    const now = performance.now(); if (!force && now - this.dernier < 1500) return; this.dernier = now;
    const foyers = [...S.carte.values()].filter(c => c.classe === 'malade' || c.classe === 'debut');
    const pos = new Map(S.plan.plants.map(p => [p[0], p]));
    const sig2 = 2 * 0.15 * 0.15;
    const val = (x, y) => { let s = 0; for (const f of foyers) { const p = pos.get(f.id); const d2 = (p[1] - x) ** 2 + (p[2] - y) ** 2; s += (f.classe === 'malade' ? 1 : 0.6) * Math.exp(-d2 / sig2); } return s; };
    // Voisins sains d'un foyer : plants analysés sains dont un des 8 voisins de grille (même rang à ± 1 pas de 6,7 cm,
    // rangs adjacents à 15 cm, diagonales à 16,4 cm) est malade ou au début. Seuil de distance 0,17 m. Définition exacte,
    // indépendante de la carte de densité, qui n'est qu'une visualisation.
    let voisins = 0;
    const R2 = 0.17 * 0.17, fp = foyers.map(f => pos.get(f.id));
    for (const [id, x, y] of S.plan.plants) {
      const c = S.carte.get(id);
      if (c && c.classe === 'saine' && fp.some(p => (p[1] - x) ** 2 + (p[2] - y) ** 2 <= R2)) voisins++;
    }
    $('k-pression').innerHTML = foyers.length ? `${voisins} <small>voisins sains</small>` : '—';
    $('k-pression-s').textContent = foyers.length ? `à surveiller · ${foyers.length} foyer${foyers.length > 1 ? 's' : ''}` : 'aucun foyer détecté';
    if (S.vue !== 'pression' && !force) { this.sale = true; return; }
    this.sale = false;
    const W = 424, H = 171, cv = document.createElement('canvas'); cv.width = W; cv.height = H;
    const ctx = cv.getContext('2d'), img = ctx.createImageData(W, H);
    for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
      const x = -1.45 + (i + 0.5) / W * 5.3, y = -0.62 + (j + 0.5) / H * 2.14;
      const v = Math.min(1, val(x, y) / 1.2), o = (j * W + i) * 4;      // le groupe scale(1,-1) retourne déjà l'image
      img.data[o] = 220 + 35 * v; img.data[o + 1] = 60 + 60 * v * v; img.data[o + 2] = 61 + 20 * v; img.data[o + 3] = Math.round(235 * Math.pow(v, 0.8));
    }
    ctx.putImageData(img, 0, 0);
    carte2d.imgPression.setAttribute('href', cv.toDataURL());
  },
};

/* ================================================================== bascule des vues de la scène */
document.querySelectorAll('#o-vue button').forEach(b => b.onclick = () => {
  S.vue = b.dataset.v;
  document.querySelectorAll('#o-vue button').forEach(x => x.classList.toggle('actif', x === b));
  const v3 = S.vue === '3d';
  $('zone3d').classList.toggle('cache', !v3); $('zone2d').classList.toggle('cache', v3);
  $('o-cam').classList.toggle('cache', !v3); $('calques').classList.toggle('cache', !v3);
  carte2d.imgPression.setAttribute('opacity', S.vue === 'pression' ? 1 : 0);
  $('legende').innerHTML = S.vue === 'pression'
    ? '<span class="echelle-pression">Pression de maladie : faible <i></i> forte</span><span class="sym"><svg><use href="#i-malade"/></svg>Malade</span><span class="sym"><svg><use href="#i-debut"/></svg>Début</span>'
    : '<span class="sym"><svg><use href="#i-malade"/></svg>Malade</span><span class="sym"><svg><use href="#i-debut"/></svg>Début d\'infection</span><span class="sym"><svg><use href="#i-saine"/></svg>Sain</span><span class="sym"><svg><use href="#i-nonvu"/></svg>Non analysé</span><span class="sym"><svg><use href="#i-traite"/></svg>Traité (3 mL)</span>';
  if (S.vue === 'pression') pression.calculer(true);
  if (!v3) carte2d.appliquerVB();
});
document.querySelectorAll('#o-cam button').forEach(b => b.onclick = () => { if (jumeau) { jumeau.modeCamera(b.dataset.m); marquerMode(b.dataset.m); } });
function marquerMode(m) { document.querySelectorAll('#o-cam button').forEach(x => x.classList.toggle('actif', x.dataset.m === m)); }
document.querySelectorAll('#calques .interrupteur').forEach(s => s.onclick = () => { s.classList.toggle('on'); if (jumeau) jumeau.calques(s.dataset.c, s.classList.contains('on')); });

/* ================================================================== frise de progression (passes x arrêts) */
function initFrise() {
  const m = 13, f = $('frise-passes');
  f.innerHTML = S.plan.passes.map((_, k) => `<div class="passe" id="fp${k}"><div class="rempli" style="width:0"></div><div class="arrets">${'<span></span>'.repeat(m)}</div>` +
    `<div class="jets"></div><span class="eti">Passe ${k + 1} · rangs ${3 * k + 1}–${3 * k + 3}</span></div>`).join('');
}
function majFrise() {
  const m = S.mission, faites = new Set(m.passes_faites || []), P = S.plan;
  const xs = P.x0 - P.x_sortie, xe = P.x0 + (P.nb_plants - 1) * P.pas + P.x_sortie;
  P.passes.forEach((y, k) => {
    const b = $('fp' + k); if (!b) return;
    let f = faites.has(k) ? 1 : 0;
    if (!f && m.passe === k + 1 && S.pose && !['terminee', 'station', 'attente'].includes(m.phase)) {
      const x = S.pose[0]; f = Math.max(0, Math.min(1, k % 2 ? (xe - x) / (xe - xs) : (x - xs) / (xe - xs)));
    }
    b.querySelector('.rempli').style.width = (f * 100) + '%';
  });
  if (majFrise.n !== S.jets.length) {
    majFrise.n = S.jets.length;
    P.passes.forEach((_, k) => { const b = $('fp' + k); if (b) b.querySelector('.jets').innerHTML = ''; });
    for (const j of S.jets) {
      const p = P.plants.find(q => q[0] === j.id); if (!p) continue;
      const r = +j.id.slice(1, j.id.indexOf('_')), k = Math.floor(r / 3), b = $('fp' + k); if (!b) continue;
      const fx = k % 2 ? (xe - p[1]) / (xe - xs) : (p[1] - xs) / (xe - xs);
      b.querySelector('.jets').insertAdjacentHTML('beforeend', `<b style="left:calc(${(fx * 100).toFixed(2)}% - 1px)"></b>`);
    }
  }
}

/* ================================================================== infobulle et sélection */
function survol(id, x, y) {
  const b = $('bulle');
  if (!id) { b.style.opacity = 0; return; }
  const c = S.carte.get(id), t = S.traites.get(id);
  b.innerHTML = `<b>${nomPlant(id)}</b><div class="ligne"><span>Diagnostic</span><span>${c ? CLASSES[c.classe] : 'Non analysé'}</span></div>` +
    (c && c.classe !== 'inconnu' ? `<div class="ligne"><span>Score</span><span>${nf(c.score, 2)}</span></div><div class="ligne"><span>Vues caméra</span><span>${c.n}</span></div>` : '') +
    `<div class="ligne"><span>Traité</span><span>${t ? `oui · ${fmtT(t.t)}` : 'non'}</span></div><div style="color:var(--text-faible);font-size:11.5px;margin-top:4px">Cliquer pour inspecter</div>`;
  b.style.opacity = 1;
  b.style.left = Math.min(x + 16, innerWidth - b.offsetWidth - 8) + 'px'; b.style.top = Math.min(y + 16, innerHeight - b.offsetHeight - 8) + 'px';
}

function selectionner(id, centrer) {
  S.selection = id;
  if (jumeau) { jumeau.selectionner(id); if (centrer && S.vue === '3d') jumeau.focus(id); }
  carte2d.selectionner(id);
  $('inspecteur').classList.add('ouvert');
  majInspecteur(true);
  remplirFoyers();
}
function fermerInspecteur() { S.selection = null; $('inspecteur').classList.remove('ouvert'); if (jumeau) jumeau.selectionner(null); carte2d.selectionner(null); remplirFoyers(); }
$('i-fermer').onclick = fermerInspecteur;

let infoPlant = null, tInfo = 0;
async function majInspecteur(complet) {
  const id = S.selection; if (!id) return;
  const now = performance.now();
  if (complet || now - tInfo > 2000) { tInfo = now; try { infoPlant = await api(`/api/plant/${id}`); } catch (e) { return; } if (S.selection !== id) return; }
  const c = S.carte.get(id), t = S.traites.get(id), p = S.plan.plants.find(q => q[0] === id);
  const cl = c ? c.classe : 'inconnu';
  $('i-titre').textContent = nomPlant(id);
  $('i-sous').textContent = `${id} · x ${nf(p[1], 3)} m · y ${nf(p[2], 3)} m`;
  // portée du portique depuis la pose actuelle
  let xr = null, yr = null, aPortee = false;
  if (S.pose) { const dx = p[1] - S.pose[0], dy = p[2] - S.pose[1], ca = Math.cos(S.pose[2]), sa = Math.sin(S.pose[2]);
    xr = ca * dx + sa * dy; yr = -sa * dx + ca * dy; aPortee = Math.abs(xr) <= S.plan.course_x + 0.002 && Math.abs(yr) <= S.plan.course_y + 0.002; }
  const libre = LIBRES.includes(S.mission.phase || 'attente') && !S.au;
  const peut = peutCommander() && libre && aPortee && S.mission.rtk_ok !== false;
  const raison = !peutCommander() ? 'compte en lecture seule' : !libre ? 'robot en mission : mettre en pause' : !aPortee ? 'hors de portée du portique' : S.mission.rtk_ok === false ? 'RTK fixé indisponible' : '';
  const vign = infoPlant && infoPlant.vignette;
  const cont = $('i-contenu');
  const corps = `
    <span class="badge ${cl}"><svg style="width:12px;height:12px"><use href="#i-${cl === 'inconnu' ? 'inconnu' : cl}"/></svg>${c ? CLASSES[cl] : 'Non analysé'}</span>
    <div class="vignette"><div class="img">${vign ? `<img src="/api/vignette/${id}.jpg?v=${c ? c.n : 0}" alt="Meilleure vue caméra de la rosette">` : '<span>Pas encore de vue caméra de cette rosette</span>'}
      ${vign ? '<svg class="reticule" viewBox="0 0 100 100"><circle cx="50" cy="50" r="44" fill="none" stroke="rgba(127,212,154,.55)" stroke-width="1" stroke-dasharray="3 3"/></svg>' : ''}</div>
      <div class="metriques">
        <div><small>Score</small><b>${c && cl !== 'inconnu' ? nf(c.score, 2) : '—'}</b></div><div><small>Vues</small><b>${c ? c.n : 0}</b></div>
        <div><small>Indice de jaunissement</small><b>${c ? nf(c.jaune, 2) : '—'}</b></div><div><small>Taches</small><b>${c ? nf(c.rouge * 100, 2) + ' %' : '—'}</b></div>
      </div></div>
    <div class="soustitre">Indice de jaunissement cumulé au fil des vues</div>
    <canvas class="mini" id="i-histo"></canvas>
    <div style="display:flex;gap:14px;font-size:11.5px;color:var(--text-secondary);margin-top:2px"><span>Seuils de la vision : malade si le pic de l'indice atteint 0,44 · début si taches ≥ 1,2 % (0,6 % si maximum local du rang)</span></div>
    <div class="bloc"><div class="soustitre">Traitement</div>
      <div class="statut-traitement">${t ? `<svg class="ico"><use href="#g-traitement"/></svg><span>Traité à ${fmtT(t.t)} (temps simulé) · ${nf(t.ml, 1)} mL · cuve restante ${nf(t.cuve_apres)} mL</span>`
        : `<svg class="ico"><use href="#g-info"/></svg><span>${cl === 'malade' || cl === 'debut' ? 'À traiter au prochain arrêt' : 'Aucun traitement prévu'}</span>`}</div>
      <div style="display:flex;align-items:center;gap:10px;margin-top:10px">
        <span class="portee ${aPortee ? 'oui' : ''}"><i></i>${aPortee ? 'À portée du portique' : 'Hors de portée'}${xr != null ? ` · (${nf(xr * 1000)} ; ${nf(yr * 1000)}) mm` : ''}</span></div>
      <div style="display:flex;gap:8px;margin-top:12px">
        <button class="btn primaire" id="i-traiter" ${peut ? '' : 'disabled'} title="${esc(raison)}"><svg><use href="#g-goutte"/></svg>${t ? "Traiter à nouveau" : "Traiter maintenant"} (3 mL)</button>
        <button class="btn" id="i-centrer"><svg><use href="#g-cible"/></svg>Centrer</button></div>
      ${!peut && raison ? `<div style="color:var(--text-faible);font-size:12px;margin-top:6px">Traitement manuel indisponible : ${esc(raison)}.</div>` : ''}
    </div>`;
  if (cont.dataset.cle !== JSON.stringify([id, c, !!t, aPortee, peut, vign])) {
    cont.dataset.cle = JSON.stringify([id, c, !!t, aPortee, peut, vign]);
    cont.innerHTML = corps;
    $('i-traiter').onclick = () => { envoyer({ action: 'traiter', id }); toast(`Traitement manuel de ${id} demandé`); };
    $('i-centrer').onclick = () => { if (jumeau && S.vue === '3d') jumeau.focus(id); };
    dessinerHisto();
  }
}
function dessinerHisto() {
  const cv = $('i-histo'); if (!cv || !infoPlant) return;
  const h = infoPlant.histo || [];
  graphe(cv, [h.map(p => [p[0], p[1]])], { unite: '', dec: 2, couleur: ['#d9b44a'], vide: 'Pas encore de mesure', seuil: 0.44, seuilTxt: 'seuil malade 0,44', ymin: 0 });
}

/* ================================================================== graphiques (canvas, une série par graphique) */
function graphe(cv, series, o) {
  const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  if (cv.width !== W * dpr) { cv.width = W * dpr; cv.height = H * dpr; }
  const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H);
  const pts = series[0].filter(p => p[1] != null);
  c.font = '11px Segoe UI, system-ui, sans-serif';
  if (pts.length < 2) { c.fillStyle = '#5f6e66'; c.fillText(o.vide || 'En attente de données', 8, H / 2); return; }
  const L = 38, R = 8, T = 8, B = 18;
  const fx = o.fmtX || fmtT;
  let x0 = o.x0 ?? pts[0][0], x1 = o.x1 ?? pts[pts.length - 1][0];
  if (x1 - x0 < 1) x1 = x0 + 1;
  let y0 = o.ymin ?? Math.min(...pts.map(p => p[1])), y1 = o.ymax ?? Math.max(...pts.map(p => p[1]));
  if (o.seuil != null) { y0 = Math.min(y0, o.seuil); y1 = Math.max(y1, o.seuil); }
  if (o.sym) { const a = Math.max(Math.abs(y0), Math.abs(y1), o.sym); y0 = -a; y1 = a; }
  if (y1 - y0 < 1e-6) { y1 += 1; y0 -= o.ymin === 0 ? 0 : 1; }
  const pad = (y1 - y0) * 0.08; if (o.ymin == null) y0 -= pad; if (o.ymax == null) y1 += pad;
  const X = x => L + (x - x0) / (x1 - x0) * (W - L - R), Y = y => T + (1 - (y - y0) / (y1 - y0)) * (H - T - B);
  // grille récessive
  c.strokeStyle = '#18221d'; c.lineWidth = 1; c.fillStyle = '#5f6e66'; c.textAlign = 'right';
  for (let i = 0; i <= 3; i++) { const v = y0 + (y1 - y0) * i / 3, y = Math.round(Y(v)) + 0.5; c.beginPath(); c.moveTo(L, y); c.lineTo(W - R, y); c.stroke(); c.fillText(nf(v, Math.abs(y1 - y0) < 10 ? 1 : 0), L - 5, y + 4); }
  c.textAlign = 'left'; c.fillText(fx(x0), L, H - 4); c.textAlign = 'right'; c.fillText(fx(x1), W - R, H - 4);
  if (o.zone) { c.fillStyle = 'rgba(251,179,21,.08)'; c.fillRect(L, Y(o.zone[1]), W - L - R, Y(o.zone[0]) - Y(o.zone[1]));
    c.setLineDash([3, 3]); c.strokeStyle = '#5a4a1a'; for (const v of o.zone) { c.beginPath(); c.moveTo(L, Y(v)); c.lineTo(W - R, Y(v)); c.stroke(); } c.setLineDash([]);
    c.fillStyle = '#b89a52'; c.textAlign = 'left'; c.fillText(o.zoneTxt || '', L + 4, Y(o.zone[1]) - 3); }
  if (o.bande) { c.fillStyle = 'rgba(127,212,154,.06)'; c.fillRect(L, Y(o.bande), W - L - R, Y(-o.bande) - Y(o.bande));
    c.setLineDash([3, 3]); c.strokeStyle = '#2c3b33'; for (const v of [o.bande, -o.bande]) { c.beginPath(); c.moveTo(L, Y(v)); c.lineTo(W - R, Y(v)); c.stroke(); } c.setLineDash([]);
    c.fillStyle = '#5f6e66'; c.textAlign = 'left'; c.fillText(`±${o.bande} mm`, L + 4, Y(o.bande) - 3); }
  if (o.seuil != null) { c.setLineDash([4, 3]); c.strokeStyle = '#6d5110'; c.beginPath(); c.moveTo(L, Y(o.seuil)); c.lineTo(W - R, Y(o.seuil)); c.stroke(); c.setLineDash([]);
    c.fillStyle = '#b89a52'; c.textAlign = 'left'; c.fillText(o.seuilTxt || '', L + 4, Y(o.seuil) - 3); }
  // série : trait de 2 px, lacunes respectées
  c.strokeStyle = o.couleur[0]; c.lineWidth = 2; c.lineJoin = 'round'; c.beginPath();
  let enCours = false;
  for (const p of series[0]) { if (p[1] == null || p[0] < x0) { enCours = false; continue; } if (!enCours) { c.moveTo(X(p[0]), Y(p[1])); enCours = true; } else c.lineTo(X(p[0]), Y(p[1])); }
  c.stroke();
  const d = pts[pts.length - 1]; c.fillStyle = o.couleur[0]; c.beginPath(); c.arc(X(d[0]), Y(d[1]), 3.5, 0, 7); c.fill();
  // réticule synchronisé
  if (survolT != null && survolT >= x0 && survolT <= x1) {
    const sx = X(survolT); c.strokeStyle = 'rgba(232,239,233,.35)'; c.lineWidth = 1; c.beginPath(); c.moveTo(sx, T); c.lineTo(sx, H - B); c.stroke();
    let best = null; for (const p of pts) if (!best || Math.abs(p[0] - survolT) < Math.abs(best[0] - survolT)) best = p;
    if (best) { c.fillStyle = '#0b0f0d'; c.strokeStyle = o.couleur[0]; c.lineWidth = 2; c.beginPath(); c.arc(X(best[0]), Y(best[1]), 4, 0, 7); c.fill(); c.stroke();
      const txt = `${nf(best[1], o.dec ?? 0)} ${o.unite} · ${fmtT(best[0])}`; c.font = '600 11.5px Segoe UI, sans-serif';
      const tw = c.measureText(txt).width + 12, bx = Math.min(Math.max(sx - tw / 2, L), W - R - tw);
      c.fillStyle = '#0c1210ee'; c.fillRect(bx, T, tw, 18); c.strokeStyle = '#2c3b33'; c.strokeRect(bx + 0.5, T + 0.5, tw - 1, 17);
      c.fillStyle = '#e8efe9'; c.textAlign = 'left'; c.fillText(txt, bx + 6, T + 13); }
  }
  cv._echelle = { X0: x0, X1: x1, L, R, W };
}
let survolT = null;
for (const id of ['g1', 'g2', 'g3']) {
  const cv = $(id);
  cv.addEventListener('mousemove', ev => { const e = cv._echelle; if (!e) return; const r = cv.getBoundingClientRect();
    survolT = e.X0 + (ev.clientX - r.left - e.L) / (e.W - e.L - e.R) * (e.X1 - e.X0); dessinerTelem(true); });
  cv.addEventListener('mouseleave', () => { survolT = null; dessinerTelem(true); });
}
let tTelem = 0;
function dessinerTelem(force) {
  const now = performance.now(); if (!force && now - tTelem < 500) return; tTelem = now;
  const t1 = S.t, t0 = t1 - 120, d = S.telem.filter(p => p[0] >= t0);
  // vitesse en moyenne glissante sur 2 s : le robot s'arrête tous les 3 plants, la valeur brute ferait un peigne illisible
  const lisse = []; let k0 = 0, somme = 0;
  for (let k = 0; k < d.length; k++) {
    somme += d[k][1];
    while (d[k][0] - d[k0][0] > 2) somme -= d[k0++][1];
    lisse.push([d[k][0], somme / (k - k0 + 1)]);
  }
  graphe($('g1'), [lisse], { unite: 'mm/s', couleur: ['#7fd49a'], ymin: 0, x0: t0, x1: t1 });
  graphe($('g2'), [d.map(p => [p[0], p[2]])], { unite: 'mm', couleur: ['#7fd49a'], sym: 12, bande: 10, x0: t0, x1: t1, dec: 1, vide: 'Mesuré en suivi de rang' });
  graphe($('g3'), [d.map(p => [p[0], p[3]])], { unite: 'mL', couleur: ['#338ced'], x0: t0, x1: t1 });
  const der = S.telem[S.telem.length - 1];
  if (der) { $('g1-v').textContent = `${nf(der[1])} mm/s`; $('g2-v').textContent = der[2] == null ? '— mm' : `${nf(der[2], 1)} mm`; $('g3-v').textContent = `${nf(der[3])} mL`; }
}
setInterval(() => dessinerTelem(false), 500);

/* ================================================================== rover : portique et direction */
function initRobot() {
  const svg = $('portique'), k = 0.5, cx = 100, cy = 56;
  el('rect', { x: cx - 170 * k, y: cy - 90 * k, width: 340 * k, height: 180 * k, rx: 5, fill: 'rgba(51,140,237,.06)', stroke: '#2b4a6b' }, svg);
  for (let i = -150; i <= 150; i += 50) el('line', { x1: cx + i * k, x2: cx + i * k, y1: cy - 90 * k, y2: cy + 90 * k, stroke: '#1b2a24' }, svg);
  for (let j = -50; j <= 50; j += 50) el('line', { x1: cx - 170 * k, x2: cx + 170 * k, y1: cy + j * k, y2: cy + j * k, stroke: '#1b2a24' }, svg);
  const R = initRobot.r = {};
  R.traverse = el('line', { x1: cx - 170 * k, x2: cx + 170 * k, stroke: '#7d8c84', 'stroke-width': 2.5 }, svg);
  R.chariot = el('rect', { width: 14, height: 10, x: -7, y: -5, rx: 2, fill: '#2f6b45', stroke: '#7fd49a' }, svg);
  R.cible = el('path', { d: 'M-5 0h10M0-5v10', stroke: '#9fc6f2', 'stroke-width': 1.3 }, svg);
  R.buse = el('circle', { r: 3.4, fill: '#338ced' }, svg);
  const t = el('text', { x: cx, y: 114, 'text-anchor': 'middle', fill: '#5f6e66', 'font-size': 9.5 }, svg); t.textContent = 'Y ±170 mm · X ±90 mm · avant ↑';
  const d = $('direction');
  el('line', { x1: 40, x2: 160, y1: 30, y2: 30, stroke: '#33403a', 'stroke-width': 2 }, d); el('line', { x1: 40, x2: 160, y1: 92, y2: 92, stroke: '#33403a', 'stroke-width': 2 }, d);
  el('line', { x1: 100, x2: 100, y1: 30, y2: 92, stroke: '#33403a', 'stroke-width': 2 }, d);
  for (const x of [40, 160]) el('rect', { x: x - 5, y: 79, width: 10, height: 26, rx: 3, fill: '#0b0f0d', stroke: '#93a39a', 'stroke-width': 1.3 }, d);
  R.roues = [40, 160].map(x => { const g = el('g', { transform: `translate(${x},30)` }, d); el('path', { d: 'M0 -16 L0 16', stroke: '#33403a', 'stroke-dasharray': '2 3' }, g);
    const r = el('rect', { x: -5, y: -13, width: 10, height: 26, rx: 3, fill: '#0b0f0d', stroke: '#e8efe9', 'stroke-width': 1.4 }, g); return r; });
  R.pivot = el('circle', { cx: 100, cy: 92, r: 3.5, fill: '#7fd49a', visibility: 'hidden' }, d);
  const t2 = el('text', { x: 100, y: 114, 'text-anchor': 'middle', fill: '#5f6e66', 'font-size': 9.5 }, d); t2.textContent = 'DS3218 · Ackermann ±60° · pivot 57,3°';
}
function majRobot() {
  const o = S.outil, p = S.pilote, R = initRobot.r; if (!R) return;
  carte2d.robotMaj();
  if (o.x != null) {
    const k = 0.5, cx = 100, cy = 56, vx = cx - o.y * 1000 * k, vy = cy - o.x * 1000 * k;
    R.traverse.setAttribute('y1', vy); R.traverse.setAttribute('y2', vy); R.chariot.setAttribute('transform', `translate(${vx},${vy})`);
    R.buse.setAttribute('cx', vx); R.buse.setAttribute('cy', vy);
    if (o.cible_x != null) R.cible.setAttribute('transform', `translate(${cx - o.cible_y * 1000 * k},${cy - o.cible_x * 1000 * k})`);
    $('o-xy').textContent = `${nf(o.x * 1000)} / ${nf(o.y * 1000)} mm`;
    $('o-nema').textContent = `${nf(o.nema_a_deg)}° / ${nf(o.nema_b_deg)}°`;
    const e = $('pompe'); e.textContent = o.pompe ? 'Pompe : jet' : 'Pompe : arrêt'; e.classList.toggle('actif', !!o.pompe);
  }
  if (p.braquage_g_deg != null) {
    R.roues[0].setAttribute('transform', `rotate(${-p.braquage_g_deg})`); R.roues[1].setAttribute('transform', `rotate(${-p.braquage_d_deg})`);
    $('p-braq').textContent = `${nf(p.braquage_g_deg, 1)}° / ${nf(p.braquage_d_deg, 1)}°`;
    $('p-roues').textContent = `${nf(p.roue_g_rad_s, 2)} / ${nf(p.roue_d_rad_s, 2)} rad/s`;
    $('mode-dir').textContent = { pivot: 'Mode pivot', ackermann: 'Ackermann', arret_urgence: 'Arrêt d\'urgence' }[p.mode] || 'À l\'arrêt';
    R.pivot.setAttribute('visibility', p.mode === 'pivot' ? 'visible' : 'hidden');
  }
}

/* ================================================================== journal */
const ICONES = { info: 'g-info', alerte: 'g-alerte', succes: 'g-succes', traitement: 'g-traitement' };
function ajouterJournal(evts) {
  const ul = $('journal');
  for (const e of evts) {
    const li = document.createElement('li'); li.className = e.niveau; li.dataset.n = e.niveau;
    li.innerHTML = `<span class="h">${esc(e.heure || fmtT(e.t))}</span><svg><use href="#${ICONES[e.niveau] || 'g-info'}"/></svg><span class="txt">${esc(e.texte)}</span>`;
    if (e.id) { li.style.cursor = 'pointer'; li.onclick = () => selectionner(e.id, true); }
    filtrerLigne(li); ul.prepend(li);
  }
  while (ul.children.length > 400) ul.lastChild.remove();
}
function filtrerLigne(li) { li.classList.toggle('cache', S.filtre !== 'tout' && li.dataset.n !== S.filtre); }
document.querySelectorAll('#f-journal button').forEach(b => b.onclick = () => {
  S.filtre = b.dataset.f; document.querySelectorAll('#f-journal button').forEach(x => x.classList.toggle('actif', x === b));
  document.querySelectorAll('#journal li').forEach(filtrerLigne);
});
document.querySelectorAll('#o-bas button').forEach(b => b.onclick = () => {
  S.bas = b.dataset.b; document.querySelectorAll('#o-bas button').forEach(x => x.classList.toggle('actif', x === b));
  for (const k of ['journal', 'foyers', 'milieu']) $('p-' + k).classList.toggle('cache', S.bas !== k);
  $('titre-bas').textContent = { journal: 'Journal', foyers: 'Foyers détectés', milieu: 'Milieu · risque cercosporiose' }[S.bas];
  remplirFoyers(); S.grapheMilieu = 0; majMilieu();
});

/* ================================================================== milieu : capteurs air / sol, risque cercosporiose */
const NIVEAUX = { faible: ['Risque faible', 'ok', 'g-succes'], modere: ['Risque modéré', 'warn', 'g-alerte'], eleve: ['Risque élevé', 'ko', 'g-alerte'] };
const heureTxt = h => h == null ? '—' : `${String(Math.floor(h)).padStart(2, '0')} h ${String(Math.floor((h % 1) * 60)).padStart(2, '0')}`;
function majMilieu() {
  const m = S.milieu; if (!m) return;
  const r = m.risque || {}, nv = NIVEAUX[r.niveau] || ['Risque —', '', 'g-info'];
  const p = $('p-climat'); p.className = 'puce ' + nv[1];
  p.querySelector('span').textContent = `${nf(m.air_t, 1)} °C · ${nf(m.air_hr, 0)} %`;
  p.title = `${nv[0]} de cercosporiose · air mesuré par le rover. Clic : onglet Milieu.`;
  if (S.bas !== 'milieu') return;
  $('mi-at').textContent = `${nf(m.air_t, 1)} °C`; $('mi-ah').textContent = `${nf(m.air_hr, 1)} %`;
  $('mi-sh').textContent = `${nf(m.sol_hum, 1)} %`; $('mi-st').textContent = `${nf(m.sol_t, 1)} °C`;
  const b = $('mi-risque'); b.className = 'risque ' + (r.niveau || '');
  b.querySelector('use').setAttribute('href', '#' + nv[2]);
  $('mi-niveau').textContent = nv[0];
  $('mi-detail').textContent = `${nf(r.joint_h, 1)} h favorables`;
  b.title = `Sur les 24 dernières heures (${heureTxt(m.heure)}, ${m.scenario_nom || ''}) : humidité ≥ 90 % pendant ${nf(r.hr90_h, 1)} h consécutives, `
    + `27 à 32 °C pendant ${nf(r.t27_32_h, 1)} h, les deux à la fois pendant ${nf(r.joint_h, 1)} h.\nRègle (cahier des charges, EF-09) : élevé si les deux `
    + `pendant au moins 5 h consécutives ; modéré si une seule des deux conditions ; faible sinon.`;
  document.querySelectorAll('#o-meteo button').forEach(x => { x.classList.toggle('actif', x.dataset.s === m.scenario); x.disabled = !peutCommander(); });
  const maintenant = performance.now();
  if (maintenant - (S.grapheMilieu || 0) < 1000) return;
  S.grapheMilieu = maintenant;
  const pts = ((S.histoMilieu || {}).points || []).slice();
  pts.push([0, m.air_t, m.air_hr]);
  const fx = h => h > -0.01 ? 'maintenant' : `${nf(h, 0)} h`;
  $('mi-g1v').textContent = `${nf(m.air_t, 1)} °C`; $('mi-g2v').textContent = `${nf(m.air_hr, 0)} %`;
  graphe($('mi-g1'), [pts.map(p => [p[0], p[1]])], { unite: '°C', dec: 1, couleur: ['#e8a33d'], x0: -24, x1: 0, fmtX: fx, zone: [27, 32], zoneTxt: '27-32 °C' });
  graphe($('mi-g2'), [pts.map(p => [p[0], p[2]])], { unite: '%', dec: 0, couleur: ['#4ba3e3'], x0: -24, x1: 0, fmtX: fx, ymax: 100, seuil: 90, seuilTxt: '90 %' });
}
document.querySelectorAll('#o-meteo button').forEach(b => b.onclick = () => envoyer({ action: 'meteo', scenario: b.dataset.s }));
$('p-climat').onclick = () => document.querySelector('#o-bas [data-b="milieu"]').click();

/* ================================================================== caméra */
let nImg = 0, tImg = performance.now();
async function camera() {
  if (!document.hidden && S.vueApp === 'mission') {
    try { const r = await fetch('/api/camera.jpg');
      if (r.status === 200) { const u = URL.createObjectURL(await r.blob()), img = $('cam'), a = img.src; img.src = u; if (a.startsWith('blob:')) URL.revokeObjectURL(a); $('cam-vide').classList.add('cache'); nImg++; }
    } catch (e) {}
  }
  const t = performance.now(); if (t - tImg > 2000) { $('cam-ips').textContent = `${nf(nImg * 1000 / (t - tImg), 1)} i/s`; nImg = 0; tImg = t; }
  setTimeout(camera, 140);
}
$('cam-plein').onclick = () => $('cam').parentElement.requestFullscreen && $('cam').parentElement.requestFullscreen();

/* ================================================================== téléopération (homme mort : commande tant que maintenue) */
const tele = { v: 0, w: 0, actif: false, touches: new Set() };
$('b-teleop').onclick = () => { $('teleop').classList.remove('cache'); };
$('teleop-fermer').onclick = fermerTeleop;
function fermerTeleop() { $('teleop').classList.add('cache'); tele.v = tele.w = 0; tele.actif = false; poignee(0, 0); }
function poignee(dx, dy) { $('poignee').style.transform = `translate(${dx}px,${dy}px)`; }
(() => {
  const m = $('manette'); let bas = false;
  const lire = ev => { const r = m.getBoundingClientRect(), R = r.width / 2 - 29; let dx = ev.clientX - r.left - r.width / 2, dy = ev.clientY - r.top - r.height / 2;
    const n = Math.hypot(dx, dy); if (n > R) { dx *= R / n; dy *= R / n; } poignee(dx, dy);
    const v = -dy / R, w = -dx / R; tele.v = Math.abs(v) < 0.12 ? 0 : v * 0.12; tele.w = Math.abs(w) < 0.12 ? 0 : w * 0.6; tele.actif = true; };
  m.addEventListener('pointerdown', ev => { bas = true; m.setPointerCapture(ev.pointerId); lire(ev); });
  m.addEventListener('pointermove', ev => bas && lire(ev));
  m.addEventListener('pointerup', () => { bas = false; tele.v = tele.w = 0; tele.actif = false; poignee(0, 0); envoyer({ action: 'teleop', v: 0, w: 0 }); });
  const T = { KeyW: 'av', KeyZ: 'av', ArrowUp: 'av', KeyS: 'ar', ArrowDown: 'ar', KeyA: 'g', KeyQ: 'g', ArrowLeft: 'g', KeyD: 'd', ArrowRight: 'd' };
  window.addEventListener('keydown', ev => { if ($('teleop').classList.contains('cache') || !T[ev.code]) return; ev.preventDefault(); tele.touches.add(T[ev.code]); clavier(); });
  window.addEventListener('keyup', ev => { if (!T[ev.code]) return; tele.touches.delete(T[ev.code]); clavier(); if (!tele.touches.size) envoyer({ action: 'teleop', v: 0, w: 0 }); });
  function clavier() { const k = tele.touches; tele.v = (k.has('av') ? 0.08 : 0) - (k.has('ar') ? 0.08 : 0); tele.w = (k.has('g') ? 0.45 : 0) - (k.has('d') ? 0.45 : 0);
    tele.actif = k.size > 0; poignee(-tele.w / 0.6 * 50, -tele.v / 0.12 * 50); }
  setInterval(() => { if (tele.actif && !$('teleop').classList.contains('cache')) envoyer({ action: 'teleop', v: tele.v, w: tele.w });
    $('teleop-val').textContent = `${nf(tele.v * 1000)} mm/s · ${nf(tele.w, 2)} rad/s${tele.v === 0 && tele.w !== 0 ? ' · pivot' : ''}`; }, 70);
  // fenêtre déplaçable
  const f = $('teleop'), tete = $('teleop-tete'); let d = null;
  tete.addEventListener('pointerdown', ev => { if (ev.target.closest('button')) return; const r = f.getBoundingClientRect(), p = f.offsetParent.getBoundingClientRect(); d = [ev.clientX - r.left + p.left, ev.clientY - r.top + p.top]; tete.setPointerCapture(ev.pointerId); });
  tete.addEventListener('pointermove', ev => { if (!d) return; f.style.left = (ev.clientX - d[0]) + 'px'; f.style.top = (ev.clientY - d[1]) + 'px'; f.style.bottom = 'auto'; f.style.transform = 'none'; });
  tete.addEventListener('pointerup', () => d = null);
})();

/* ================================================================== bilan de mission (vérité terrain) */
async function ouvrirDernierBilan() {
  try { const l = await api('/api/rapports'); if (l.length) ouvrirBilan(l[0].nom, true); } catch (e) {}
}
function rendreBilan(r, cible) {
  const pc = r.par_classe || {}, vp = r.vrais_positifs, fp = (r.faux_positifs || []).length, fn = (r.oublis || []).length, vn = r.plants - r.plants_atteints - fp;
  const erreurs = (r.jets || []).map(j => j.erreur_mm).filter(v => v != null);
  cible.innerHTML = `
    <div class="grille-bilan">
      <div class="kpi"><div class="l">Rappel</div><div class="v">${nf((r.rappel ?? 0) * 100)} <small>%</small></div><div class="s">${vp} / ${r.plants_atteints} plants atteints traités</div></div>
      <div class="kpi"><div class="l">Précision</div><div class="v">${nf((r.precision ?? 0) * 100)} <small>%</small></div><div class="s">${fp} traitement(s) inutile(s)</div></div>
      <div class="kpi"><div class="l">Erreur de jet</div><div class="v">${nf(r.erreur_jet_moy_mm, 1)} <small>mm</small></div><div class="s">max ${nf(r.erreur_jet_max_mm, 1)} mm · empreinte Ø 117 mm</div></div>
      <div class="kpi"><div class="l">Eau · durée</div><div class="v">${nf(r.eau_ml)} <small>mL</small></div><div class="s">${r.duree_min != null ? nf(r.duree_min, 1) + ' min (temps simulé)' : 'mission interrompue'}</div></div>
    </div>
    <div class="deux">
      <div><div class="soustitre">Matrice de confusion (traitement vs vérité terrain)</div>
        <div class="matrice">
          <div></div><div class="t">Traité</div><div class="t">Non traité</div>
          <div class="t">Atteint</div><div class="c" style="background:rgba(10,172,35,.16);border-color:#1d5a2c">${vp}<small>bien traités</small></div><div class="c" style="background:${fn ? 'rgba(220,60,61,.18)' : 'transparent'}">${fn}<small>oublis</small></div>
          <div class="t">Sain</div><div class="c" style="background:${fp ? 'rgba(251,179,21,.14)' : 'transparent'}">${fp}<small>faux positifs</small></div><div class="c" style="background:rgba(10,172,35,.08)">${vn}<small>épargnés</small></div>
        </div>
        <div style="margin-top:14px" class="soustitre">Par stade</div>
        ${['malade', 'debut'].map(e => { const p = pc[e] || { total: 0, traites: 0 }; const f = p.total ? p.traites / p.total : 0;
          return `<div style="display:grid;grid-template-columns:130px 1fr 60px;gap:10px;align-items:center;margin:6px 0"><span class="sym"><svg><use href="#i-${e}"/></svg>${CLASSES[e]}</span>
            <div class="jauge" style="margin:0;height:8px"><i style="width:${f * 100}%;background:#338ced"></i></div><b style="text-align:right">${p.traites}/${p.total}</b></div>`; }).join('')}
      </div>
      <div><div class="soustitre">Distribution de l'erreur de jet réelle (pointe de buse → cœur de rosette)</div>
        <canvas id="h-erreurs" style="width:100%;height:190px;display:block"></canvas>
        <div style="color:var(--text-faible);font-size:12px;margin-top:4px">${erreurs.length} jets · ${r.jets_hors_cible || 0} sur un autre plant · mesure du nœud bilan (pose exacte Gazebo)</div></div>
    </div>
    ${r.milieu ? `<div class="soustitre" style="margin-top:14px">Milieu pendant la mission · ${esc(r.milieu.mesures)} mesures (${esc(r.milieu.scenario)})</div>
      <div style="display:flex;gap:18px;flex-wrap:wrap;align-items:center;font-size:12.5px;color:var(--text-secondary)">
        <span>Air <b>${nf(r.milieu.air_t[0], 1)} à ${nf(r.milieu.air_t[2], 1)} °C</b> · <b>${nf(r.milieu.air_hr[0])} à ${nf(r.milieu.air_hr[2])} %</b></span>
        <span>Sol <b>${nf(r.milieu.sol_hum[0], 1)} à ${nf(r.milieu.sol_hum[2], 1)} %</b> · <b>${nf(r.milieu.sol_t[1], 1)} °C</b></span>
        <span>${esc((NIVEAUX[r.milieu.risque_fin] || ['Risque —'])[0])} en fin de mission</span>
        ${r.milieu.fichier ? `<a class="btn petit" href="/api/rapports/${esc(r.milieu.fichier)}"><svg><use href="#g-dl"/></svg>Mesures (CSV)</a>` : ''}</div>` : ''}`;
  requestAnimationFrame(() => histogramme($('h-erreurs'), erreurs));
}
function histogramme(cv, v) {
  if (!cv) return; const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight; cv.width = W * dpr; cv.height = H * dpr;
  const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.font = '11px Segoe UI, sans-serif';
  if (!v.length) { c.fillStyle = '#5f6e66'; c.fillText('Aucun jet', 8, H / 2); return; }
  const pas = 2, nb = Math.max(6, Math.ceil(Math.max(...v) / pas) + 1), b = new Array(nb).fill(0);
  for (const x of v) b[Math.min(nb - 1, Math.floor(x / pas))]++;
  const L = 30, B = 20, T = 10, mx = Math.max(...b), bw = (W - L - 6) / nb;
  c.fillStyle = '#5f6e66'; c.textAlign = 'right';
  for (let i = 0; i <= 2; i++) { const y = T + (H - T - B) * (1 - i / 2); c.fillText(Math.round(mx * i / 2), L - 6, y + 4); c.strokeStyle = '#18221d'; c.beginPath(); c.moveTo(L, y + 0.5); c.lineTo(W, y + 0.5); c.stroke(); }
  c.textAlign = 'center';
  b.forEach((n, i) => { const h = (H - T - B) * n / mx, x = L + i * bw + 1; c.fillStyle = '#338ced';
    if (h > 0) { c.beginPath(); c.roundRect(x, H - B - h, bw - 2, h, [4, 4, 0, 0]); c.fill(); }
    if (i % 2 === 0) { c.fillStyle = '#5f6e66'; c.fillText(`${i * pas}`, x + bw / 2 - 1, H - 5); } });
  c.textAlign = 'right'; c.fillText('mm', W - 2, H - 5);
}
async function ouvrirBilan(nom, auto) {
  let r; try { r = await api(`/api/rapports/${nom}`); } catch (e) { toast(e.message, 'ko'); return; }
  document.querySelectorAll('.voile').forEach(v => v.remove());
  const v = html(`<div class="voile"><div class="fenetre"><header><svg class="ico" style="width:22px;height:22px"><use href="#g-succes"/></svg>
    <div><h2>${auto ? 'Mission terminée' : 'Rapport de mission'}</h2><div style="color:var(--text-secondary);font-size:12.5px">${esc((r.date || "").replace("T", " à "))} · cran ${esc(r.cran)} · comparé à la vérité terrain</div></div>
    <span style="flex:1"></span><button class="btn petit" id="v-verite"><svg><use href="#g-oeil"/></svg>Vérité terrain dans le jumeau</button>
    <button class="btn petit" id="v-json"><svg><use href="#g-dl"/></svg>JSON</button><button class="btn petit" id="v-csv"><svg><use href="#g-dl"/></svg>CSV</button>
    <button class="btn petit" id="v-imp"><svg><use href="#g-imprimer"/></svg>Imprimer</button><button class="btn petit fantome" id="v-fermer"><svg><use href="#g-croix"/></svg></button></header>
    <div class="contenu" id="v-corps"></div></div></div>`);
  $('fenetres').appendChild(v);
  rendreBilan(r, $('v-corps'));
  v.onclick = ev => { if (ev.target === v) v.remove(); };
  $('v-fermer').onclick = () => v.remove();
  $('v-imp').onclick = () => print();
  $('v-json').onclick = () => telecharger(`${nom}.json`, JSON.stringify(r, null, 1), 'application/json');
  $('v-csv').onclick = () => telecharger(`${nom}_jets.csv`, 'plant;etat_reel;erreur_mm;plant_touche;ml;t\n' + (r.jets || []).map(j => [j.id, j.etat_reel, j.erreur_mm, j.plant_touche, j.ml, j.t].join(';')).join('\n'), 'text/csv');
  $('v-verite').onclick = async () => {
    try { const vt = await api('/api/verite'); jumeau && jumeau.definirVerite(vt); v.remove(); toast('Vérité terrain affichée : anneau jaune = rosette réellement atteinte (épais : malade, fin : début)'); }
    catch (e) { toast(e.message, 'alerte'); }
  };
}
function telecharger(nom, contenu, type) { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([contenu], { type })); a.download = nom; a.click(); }

/* ================================================================== vues : rapports et administration */
document.querySelectorAll('.rail button[data-vue]').forEach(b => b.onclick = () => montrerVue(b.dataset.vue));
function montrerVue(v) {
  S.vueApp = v;
  document.querySelectorAll('.rail button[data-vue]').forEach(x => x.classList.toggle('actif', x.dataset.vue === v));
  for (const n of ['mission', 'rapports', 'admin']) $('vue-' + n).classList.toggle('cache', n !== v);
  if (v === 'rapports') chargerRapports();
  if (v === 'admin') { chargerComptes(); chargerAudit(); }
}
async function chargerRapports() {
  const l = await api('/api/rapports'), c = $('l-rapports');
  if (!l.length) { c.innerHTML = '<div class="vide-msg">Aucun rapport : terminez une mission.</div>'; $('d-rapport').innerHTML = ''; return; }
  c.innerHTML = l.map(r => `<button data-n="${r.nom}"><span class="d">${esc((r.date || '').replace('T', ' · '))}</span><span class="r">${nf((r.rappel ?? 0) * 100)} %</span>
    <span class="m">cran ${esc(r.cran)} · ${r.traites}/${r.atteints} traités · erreur ${nf(r.erreur_moy, 1)} mm · ${r.duree != null ? nf(r.duree, 1) + ' min' : 'interrompue'}</span></button>`).join('');
  const ouvrir = async nom => { c.querySelectorAll('button').forEach(b => b.classList.toggle('actif', b.dataset.n === nom));
    const r = await api(`/api/rapports/${nom}`); const d = $('d-rapport');
    d.innerHTML = `<section class="carte"><header><h2>${esc((r.date || "").replace("T", " à "))} · cran ${esc(r.cran)}</h2><span class="esp"></span><button class="btn petit" id="r-ouvrir"><svg><use href="#g-plein"/></svg>Ouvrir</button></header><div class="corps" id="r-corps"></div></section>`;
    rendreBilan(r, $('r-corps')); $('r-ouvrir').onclick = () => ouvrirBilan(nom); };
  c.querySelectorAll('button').forEach(b => b.onclick = () => ouvrir(b.dataset.n));
  ouvrir(l[0].nom);
}
const ROLES = { admin: 'Administrateur', operateur: 'Opérateur', observateur: 'Observateur' };
async function chargerComptes() {
  const l = await api('/api/utilisateurs');
  $('t-comptes').innerHTML = l.map(u => `<tr><td><b>${esc(u.nom)}</b>${u.en_ligne ? ' <span class="etiquette" style="margin-left:6px">en ligne</span>' : ''}</td>
    <td><select data-role="${esc(u.nom)}" class="champ" style="height:30px;border-radius:8px;background:var(--surface-0);color:var(--text-primary);border:1px solid var(--bord-fort)">
      ${Object.entries(ROLES).map(([k, v]) => `<option value="${k}" ${k === u.role ? 'selected' : ''}>${v}</option>`).join('')}</select></td>
    <td>${esc(u.cree)}</td><td>${esc(u.dernier || '—')}</td>
    <td class="num"><button class="btn petit" data-mdp="${esc(u.nom)}">Mot de passe</button> <button class="btn petit danger" data-sup="${esc(u.nom)}" ${u.nom === S.session.nom ? 'disabled' : ''}>Supprimer</button></td></tr>`).join('');
  $('t-comptes').querySelectorAll('select').forEach(s => s.onchange = async () => { try { await api('/api/utilisateurs', { op: 'role', nom: s.dataset.role, role: s.value }); toast('Rôle modifié'); } catch (e) { toast(e.message, 'ko'); chargerComptes(); } });
  $('t-comptes').querySelectorAll('[data-sup]').forEach(b => b.onclick = async () => { if (!confirm(`Supprimer le compte ${b.dataset.sup} ?`)) return;
    try { await api('/api/utilisateurs', { op: 'supprimer', nom: b.dataset.sup }); toast('Compte supprimé'); chargerComptes(); chargerAudit(); } catch (e) { toast(e.message, 'ko'); } });
  $('t-comptes').querySelectorAll('[data-mdp]').forEach(b => b.onclick = () => fenetreMdp(b.dataset.mdp));
}
async function chargerAudit() {
  const l = await api('/api/audit');
  $('t-audit').innerHTML = l.map(a => `<tr><td>${esc(a.t.replace('T', ' '))}</td><td>${esc(a.qui)}</td><td>${esc(a.action)}</td><td>${esc(a.detail)}</td></tr>`).join('');
}
$('b-audit').onclick = chargerAudit;
$('f-compte').onsubmit = async ev => { ev.preventDefault(); $('n-err').textContent = '';
  try { await api('/api/utilisateurs', { op: 'creer', nom: $('n-nom').value.trim().toLowerCase(), role: $('n-role').value, mdp: $('n-mdp').value });
    toast('Compte créé'); ev.target.reset(); chargerComptes(); chargerAudit(); } catch (e) { $('n-err').textContent = e.message; } };
function fenetreMdp(pour) {
  const moi = !pour;
  const v = html(`<div class="voile"><div class="fenetre etroite"><header><h2>${moi ? 'Changer mon mot de passe' : `Nouveau mot de passe pour ${esc(pour)}`}</h2></header><div class="contenu"><form id="f-mdp">
    ${moi ? '<div class="champ"><label>Mot de passe actuel</label><input type="password" id="m-a" autocomplete="current-password" required></div>' : ''}
    <div class="champ"><label>Nouveau mot de passe</label><input type="password" id="m-n" autocomplete="new-password" required></div>
    <div class="champ"><label>Confirmer</label><input type="password" id="m-c" autocomplete="new-password" required></div>
    <div class="erreur" id="m-e"></div><div style="display:flex;gap:8px;justify-content:flex-end"><button type="button" class="btn" id="m-x">Annuler</button><button class="btn primaire" type="submit">Enregistrer</button></div>
  </form></div></div></div>`);
  $('fenetres').appendChild(v); $('m-x').onclick = () => v.remove();
  $('f-mdp').onsubmit = async ev => { ev.preventDefault();
    if ($('m-n').value !== $('m-c').value) { $('m-e').textContent = 'Les deux mots de passe diffèrent.'; return; }
    try { if (moi) await api('/api/mot_de_passe', { ancien: $('m-a').value, nouveau: $('m-n').value }); else await api('/api/utilisateurs', { op: 'mdp', nom: pour, mdp: $('m-n').value });
      v.remove(); toast('Mot de passe enregistré'); } catch (e) { $('m-e').textContent = e.message; } };
}

/* ================================================================== menu utilisateur */
$('u-chip').onclick = ev => { if (!ev.target.closest('.menu')) $('u-menu').classList.toggle('cache'); };
document.addEventListener('click', ev => { if (!ev.target.closest('#u-chip')) $('u-menu').classList.add('cache'); });
$('u-mdp').onclick = () => fenetreMdp(null);
$('u-sortie').onclick = async () => { await api('/api/deconnexion', {}); location.href = '/connexion'; };
$('u-qualite').onclick = () => { if (!jumeau) return; const q = jumeau.qualite === 'haute' ? 'equilibree' : 'haute'; jumeau.definirQualite(q); majQualite(); };
function majQualite() { $('u-qualite').querySelector('span').textContent = `Rendu 3D : ${jumeau && jumeau.qualite === 'equilibree' ? 'équilibré (rapide)' : 'haute qualité'}`; }

/* ================================================================== démarrage */
(async () => {
  try { S.session = await api('/api/session'); } catch (e) { return; }
  if (!S.session.connecte) { location.href = '/connexion'; return; }
  $('u-nom').textContent = S.session.nom; $('u-av').textContent = S.session.nom.slice(0, 2).toUpperCase();
  $('u-role').textContent = ROLES[S.session.role]; $('b-cran').textContent = S.session.cran;
  $('rail-admin').classList.toggle('cache', S.session.role !== 'admin');
  S.plan = await api('/api/plan');
  S.vueApp = 'mission';
  carte2d.init(); initFrise(); initRobot();
  connecter(); camera();
  try {
    $('chargement-txt').textContent = 'Chargement des maillages SolidWorks du PR0…';
    const [man, bin] = await Promise.all([api('/api/jumeau.json'), fetch('/api/jumeau.bin').then(r => r.arrayBuffer())]);
    let champ = null;   // rosettes exactes du monde Gazebo (forme et pose) ; à défaut, rosettes procédurales
    try { champ = await Promise.all([api('/api/champ/json'), fetch('/api/champ/bin').then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); })]); }
    catch (e) { console.warn('rosettes Gazebo indisponibles', e); }
    let decor = null;   // monde Gazebo converti (sol, planche, station, hangar, haies, arbres) ; à défaut, décor dessiné
    try { decor = await Promise.all([api('/api/decor/json'), fetch('/api/decor/bin').then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); })]); }
    catch (e) { console.warn('décor Gazebo indisponible', e); }
    $('chargement-txt').textContent = 'Construction de la scène…';
    await new Promise(r => setTimeout(r, 30));
    jumeau = new Jumeau($('zone3d'), S.plan, man, bin, { survol, clic: id => selectionner(id, false), mode: marquerMode }, champ, decor);
    window.__jumeau = jumeau;
    jumeau.majCarte(S.carte, new Set(S.traites.keys()));
    majQualite();
    $('chargement').remove();
  } catch (e) {
    console.error(e);
    $('chargement-txt').textContent = (/webgl/i.test(String(e)) ? 'Rendu 3D indisponible sur ce poste (WebGL)' : 'Échec de construction du jumeau 3D (' + (e.message || e) + ')') + ' : utilisez la carte sanitaire.';
  }
})();
