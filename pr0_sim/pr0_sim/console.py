"""Centre de commande du PR0 : serveur de la console web (http://127.0.0.1:8765).

  - comptes à rôles (administrateur, opérateur, observateur), mots de passe hachés scrypt, sessions à cookie
    HttpOnly / SameSite=Strict, limitation des tentatives, journal d'audit ; premier lancement : création
    du compte administrateur depuis ce PC ;
  - n'écoute que sur la boucle locale ; WebSocket refusé si l'origine n'est pas la console elle-même ;
  - diffusion en direct (WebSocket, 10 Hz) : mission, outil, pilote, RTK, pose, articulations, carte sanitaire,
    jets, événements, télémétrie ; caméra annotée et vignettes des rosettes en JPEG ;
  - commandes filtrées par rôle : mission, traitement manuel, scénarios RTK, téléopération bornée ;
    l'arrêt d'urgence reste accessible à tous les rôles, son réarmement est réservé aux opérateurs ;
  - jumeau numérique : maillages SolidWorks du modèle Gazebo servis en binaire compact au navigateur (Three.js).
Données : ~/.pr0_console (ou $PR0_CONSOLE_DATA) : comptes et journal d'audit, à ne pas partager.
"""
import asyncio
import base64
import collections
import glob
import hashlib
import hmac
import json
import math
import os
import re
import secrets
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
import tornado.ioloop
import tornado.web
import tornado.websocket
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String

from . import geometrie as G
from .commun import QOS_ETAT, PlanSemis, charger_json, lacet

DATA = os.path.expanduser(os.environ.get('PR0_CONSOLE_DATA', '~/.pr0_console'))
RAPPORTS = os.path.expanduser(os.environ.get('PR0_RAPPORTS', '~/pr0_rapports'))
COOKIE = 'pr0_session'
ROLES = ('admin', 'operateur', 'observateur')
NOM_RE = re.compile(r'^[a-z0-9._-]{3,32}$')
ID_RE = re.compile(r'^r\d{1,2}_p\d{2}$')
RAPPORT_RE = re.compile(r'^bilan_\d{8}_\d{6}$')
INACTIVITE_S = 8 * 3600
PHASES_LIBRES = ('attente', 'station', 'terminee', 'pause')


# ============================================================================================ comptes et audit
def _b64(b):
    return base64.b64encode(b).decode()


def hacher(mdp, sel=None):
    sel = sel or os.urandom(16)
    h = hashlib.scrypt(mdp.encode(), salt=sel, n=2 ** 14, r=8, p=1, dklen=32)
    return f'scrypt$14$8$1${_b64(sel)}${_b64(h)}'


def verifier_mdp(mdp, stocke):
    try:
        _, n, r, p, sel, h = stocke.split('$')
        calc = hashlib.scrypt(mdp.encode(), salt=base64.b64decode(sel), n=2 ** int(n), r=int(r), p=int(p), dklen=32)
        return hmac.compare_digest(calc, base64.b64decode(h))
    except Exception:
        return False


FAUX_HASH = hacher(secrets.token_urlsafe(12))      # temps de réponse constant si le compte n'existe pas


def mdp_invalide(mdp, nom):
    if not isinstance(mdp, str) or len(mdp) < 10:
        return 'Le mot de passe doit contenir au moins 10 caractères.'
    if mdp.lower() == nom.lower() or not (re.search(r'[A-Za-z]', mdp) and re.search(r'\d', mdp)):
        return 'Le mot de passe doit mélanger lettres et chiffres et différer du nom.'
    return None


class Comptes:
    def __init__(self):
        os.makedirs(DATA, exist_ok=True)
        os.chmod(DATA, 0o700)
        self.chemin = os.path.join(DATA, 'comptes.json')
        self.audit_chemin = os.path.join(DATA, 'audit.log')
        self.comptes = json.load(open(self.chemin)) if os.path.exists(self.chemin) else {}
        self.sessions = {}
        self.echecs = collections.defaultdict(list)
        self.verrou = threading.Lock()

    def sauver(self):
        tmp = self.chemin + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.comptes, f, indent=1)
        os.chmod(tmp, 0o600)
        os.replace(tmp, self.chemin)

    def audit(self, qui, action, detail=''):
        ligne = json.dumps(dict(t=time.strftime('%Y-%m-%dT%H:%M:%S'), qui=qui, action=action, detail=detail),
                           ensure_ascii=False)
        with self.verrou, open(self.audit_chemin, 'a') as f:
            f.write(ligne + '\n')
        os.chmod(self.audit_chemin, 0o600)

    def lire_audit(self, n=300):
        if not os.path.exists(self.audit_chemin):
            return []
        lignes = open(self.audit_chemin).read().splitlines()[-n:]
        return [json.loads(l) for l in reversed(lignes) if l.strip()]

    def creer(self, nom, mdp, role):
        self.comptes[nom] = dict(hash=hacher(mdp), role=role, cree=time.strftime('%Y-%m-%d %H:%M'), dernier=None)
        self.sauver()

    def bloque(self, ip):
        maintenant = time.time()
        self.echecs[ip] = [t for t in self.echecs[ip] if maintenant - t < 60]
        return len(self.echecs[ip]) >= 5

    def connecter(self, nom, mdp, ip):
        c = self.comptes.get(nom)
        ok = verifier_mdp(mdp, c['hash'] if c else FAUX_HASH) and c is not None
        if not ok:
            self.echecs[ip].append(time.time())
            return None
        c['dernier'] = time.strftime('%Y-%m-%d %H:%M')
        self.sauver()
        jeton = secrets.token_urlsafe(32)
        self.sessions[jeton] = dict(nom=nom, role=c['role'], vu=time.time())
        return jeton

    def session(self, jeton):
        s = self.sessions.get(jeton or '')
        if not s:
            return None
        if time.time() - s['vu'] > INACTIVITE_S or s['nom'] not in self.comptes:
            self.sessions.pop(jeton, None)
            return None
        s['vu'] = time.time()
        s['role'] = self.comptes[s['nom']]['role']
        return s

    def fermer_sessions(self, nom):
        for j in [j for j, s in self.sessions.items() if s['nom'] == nom]:
            self.sessions.pop(j, None)


# ============================================================================================ jumeau numérique
def construire_jumeau(pkg, cran):
    """Maillages du modèle Gazebo -> manifeste JSON + binaire (positions float32, normales int8, triangles)."""
    sdf = os.path.join(pkg, 'models', f'pr0_{cran}', 'model.sdf')
    modele = ET.parse(sdf).getroot().find('model')
    poses = {}
    liens, morceaux, blocs = [], [], []
    decalage = 0
    for l in modele.findall('link'):
        nom = l.get('name')
        poses[nom] = [float(v) for v in (l.findtext('pose') or '0 0 0 0 0 0').split()][:3]
        for v in l.findall('visual'):
            uri = v.findtext('geometry/mesh/uri')
            if not uri:
                continue
            f = os.path.join(pkg, 'models', uri[len('model://'):])
            lignes = open(f).read().split('\n')
            P = np.array(' '.join(x[2:] for x in lignes if x.startswith('v ')).split(), np.float32).reshape(-1, 3)
            N = np.array(' '.join(x[3:] for x in lignes if x.startswith('vn ')).split(), np.float32).reshape(-1, 3)
            N = np.clip(np.rint(N * 127), -127, 127).astype(np.int8)
            pad = (-len(N) * 3) % 4
            diff = [float(x) for x in (v.findtext('material/diffuse') or '0.7 0.7 0.7 1').split()]
            morceaux.append(dict(lien=nom, n=len(P), pos=decalage, nrm=decalage + P.nbytes, couleur=diff[:3],
                                 alpha=diff[3] if len(diff) > 3 else 1.0,
                                 metal=float(v.findtext('material/pbr/metal/metalness') or 0),
                                 rugosite=float(v.findtext('material/pbr/metal/roughness') or 0.6)))
            blocs += [P.tobytes(), N.tobytes(), b'\0' * pad]
            decalage += P.nbytes + N.nbytes + pad
    for j in modele.findall('joint'):
        parent, enfant = j.findtext('parent'), j.findtext('child')
        pp, pe = poses.get(parent, [0, 0, 0]), poses[enfant]
        liens.append(dict(nom=enfant, parent=parent, articulation=j.get('name'), type=j.get('type'),
                          axe=[float(v) for v in j.findtext('axis/xyz').split()],
                          origine=[round(pe[k] - pp[k], 5) for k in range(3)]))
    return dict(cran=cran, liens=liens, morceaux=morceaux), b''.join(blocs)


def lire_obj(f):
    """OBJ indexé (v/vt/vn, faces polygonales) -> triangles à plat : positions, normales, coordonnées de texture."""
    V, T, N, P, U, M = [], [], [], [], [], []
    for l in open(f):
        a = l.split()
        if not a:
            continue
        if a[0] == 'v':
            V.append([float(x) for x in a[1:4]])
        elif a[0] == 'vt':
            T.append([float(x) for x in a[1:3]])
        elif a[0] == 'vn':
            N.append([float(x) for x in a[1:4]])
        elif a[0] == 'f':
            idx = [c.split('/') for c in a[1:]]
            for k in range(1, len(idx) - 1):
                for c in (idx[0], idx[k], idx[k + 1]):
                    P.append(V[int(c[0]) - 1])
                    U.append(T[int(c[1]) - 1] if len(c) > 1 and c[1] else [0.0, 0.0])
                    M.append(N[int(c[2]) - 1] if len(c) > 2 and c[2] else [0.0, 0.0, 1.0])
    return (np.array(P, np.float32), np.array(M, np.float32), np.array(U, np.float32))


PLANT_SDF_RE = re.compile(r'<model name="(r\d+_p\d+)"><static>true</static><pose>([^<]+)</pose>.*?'
                          r'pr0_betterave_\w+?_([ab])/meshes/plant\.obj</uri><scale>([^<]+)</scale>')


def construire_champ(pkg, cran):
    """Les 333 rosettes telles que Gazebo les place (pose, lacet, échelle, variante a/b), avec les maillages du monde.
    Seule la forme est reprise : toutes reçoivent la texture saine. L'état réel (malade / début) n'est jamais
    transmis ici ; il n'est révélé qu'en fin de mission par /api/verite."""
    monde = open(os.path.join(pkg, 'worlds', f'parcelle_pr0_{cran}.sdf')).read()
    plants = []
    for pid, pose, var, ech in PLANT_SDF_RE.findall(monde):
        p = [float(v) for v in pose.split()]
        s = [float(v) for v in ech.split()]
        plants.append([pid, var, round(p[0], 4), round(p[1], 4), round(p[5], 4), s[0], s[2]])
    variantes, blocs, decalage = {}, [], 0
    for var in ('a', 'b'):
        P, N, U = lire_obj(os.path.join(pkg, 'models', f'pr0_betterave_saine_{var}', 'meshes', 'plant.obj'))
        variantes[var] = dict(n=len(P), pos=decalage, nrm=decalage + P.nbytes, uv=decalage + P.nbytes + N.nbytes,
                              hauteur=float(P[:, 2].max()), texture=f'/api/champ/feuille_{var}.png')
        blocs += [P.tobytes(), N.tobytes(), U.tobytes()]
        decalage += P.nbytes + N.nbytes + U.nbytes
    return dict(cran=cran, variantes=variantes, plants=plants), b''.join(blocs)


def matrice_pose(texte):
    """Pose SDF « x y z roulis tangage lacet » -> matrice homogène 4x4 (R = Rz Ry Rx, convention Gazebo)."""
    x, y, z, r, p, w = ([float(v) for v in (texte or '').split()] + [0.0] * 6)[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    M = np.eye(4)
    M[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                 [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                 [-sp, cp * sr, cp * cr]]
    M[:3, 3] = [x, y, z]
    return M


def construire_decor(pkg, cran):
    """Tout le monde Gazebo sauf le rover et les rosettes (sol, planche, bordures, piquets, station, panneau, hangar,
    haies, arbres), converti tel quel : mêmes primitives, maillages, matériaux, textures et poses que dans Gazebo.
    Le jumeau 3D montre ainsi exactement la scène simulée, sans décor redessiné à la main."""
    racine = ET.parse(os.path.join(pkg, 'worlds', f'parcelle_pr0_{cran}.sdf')).getroot().find('world')
    modeles = []                                   # (élément <model>, matrice monde, nom du modèle source)
    for inc in racine.findall('include'):
        m = inc.findtext('uri')[len('model://'):]
        sdf = ET.parse(os.path.join(pkg, 'models', m, 'model.sdf')).getroot().find('model')
        modeles.append((sdf, matrice_pose(inc.findtext('pose')), m))
    for mod in racine.findall('model'):
        if not re.match(r'r\d+_p\d+$', mod.get('name', '')):
            modeles.append((mod, np.eye(4), None))
    visuels, maillages, blocs, textures, decalage = [], {}, [], {}, 0
    for mod, M0, _ in modeles:
        M0 = M0 @ matrice_pose(mod.findtext('pose'))
        for lien in mod.findall('link'):
            M1 = M0 @ matrice_pose(lien.findtext('pose'))
            for vis in lien.findall('visual'):
                M = M1 @ matrice_pose(vis.findtext('pose'))
                g = vis.find('geometry')
                d = dict(m=[round(float(v), 6) for v in M.T.reshape(-1)],     # ordre colonne (Three.js)
                         ombre=(vis.findtext('cast_shadows') or 'true').strip() != 'false')
                if g.find('box') is not None:
                    d.update(type='boite', taille=[float(v) for v in g.findtext('box/size').split()])
                elif g.find('cylinder') is not None:
                    d.update(type='cylindre', rayon=float(g.findtext('cylinder/radius')), longueur=float(g.findtext('cylinder/length')))
                elif g.find('sphere') is not None:
                    d.update(type='sphere', rayon=float(g.findtext('sphere/radius')))
                elif g.find('mesh') is not None:
                    uri = g.findtext('mesh/uri')[len('model://'):]
                    if not uri.endswith('.obj'):
                        continue
                    if uri not in maillages:
                        P, N, U = lire_obj(os.path.join(pkg, 'models', uri))
                        maillages[uri] = dict(n=len(P), pos=decalage, nrm=decalage + P.nbytes, uv=decalage + P.nbytes + N.nbytes)
                        blocs += [P.tobytes(), N.tobytes(), U.tobytes()]
                        decalage += P.nbytes + N.nbytes + U.nbytes
                    d.update(type='maillage', maillage=uri,
                             echelle=[float(v) for v in (g.findtext('mesh/scale') or '1 1 1').split()])
                else:
                    continue
                mat = vis.find('material')
                lire = lambda chemin, defaut: [float(v) for v in ((mat.findtext(chemin) if mat is not None else None) or defaut).split()]
                coul = lire('diffuse', '0.7 0.7 0.7 1')
                d['mat'] = dict(couleur=coul[:3], opacite=coul[3] if len(coul) > 3 else 1.0,
                                emissif=lire('emissive', '0 0 0 1')[:3],
                                rugosite=lire('pbr/metal/roughness', '0.8')[0], metal=lire('pbr/metal/metalness', '0')[0])
                carte = mat.findtext('pbr/metal/albedo_map') if mat is not None else None
                if carte:
                    rel = carte[len('model://'):]
                    textures[rel] = os.path.join(pkg, 'models', rel)
                    d['mat']['texture'] = '/api/decor/tex/' + rel
                visuels.append(d)
    return dict(cran=cran, visuels=visuels, maillages=maillages), b''.join(blocs), textures


# ============================================================================================ nœud ROS
class Console(Node):
    def __init__(self):
        super().__init__('console')
        self.cran = self.declare_parameter('cran', 'T3').value
        self.port = int(self.declare_parameter('port', 8765).value)
        self.vignettes = self.declare_parameter('vignettes', '/tmp/pr0_vignettes').value
        self.plan = PlanSemis.depuis_parametres(self)
        self.pkg = get_package_share_directory('pr0_sim')
        self.v = threading.Lock()
        self.mission, self.outil, self.pilote, self.rtk = {}, {}, {}, {}
        self.pose = None
        self.vitesse = 0.0
        self.joints = {}
        self.carte, self.version_carte = {}, 0
        self.histo = collections.defaultdict(lambda: collections.deque(maxlen=120))
        self.jets, self.evenements, self.trajet, self.telem = [], [], [], []
        self.jpeg, self.t_img = None, 0.0
        self.rtf, self._rtf_ref = None, None
        self.au = False
        self.milieu, self.histo_milieu, self.version_milieu = {}, None, 0
        self.mesures_milieu = collections.deque(maxlen=20000)     # ~2 h 45 à 2 mesures/s, pour l'export CSV
        self.pub_meteo = self.create_publisher(String, '/pr0/milieu/scenario', QOS_ETAT)
        # liaison opérateur : chaque signe de vie d'une console opérateur (5 fois par seconde) est relayé aussitôt,
        # depuis le fil du serveur web, sur /pr0/liaison ; le nœud mission arrête le robot s'il n'en reçoit plus
        # pendant 0,5 s (exigence : arrêt complet < 1 s). Pas de minuterie ici : le relais ne dépend pas de la charge du nœud.
        self.pub_liaison = self.create_publisher(String, '/pr0/liaison', 10)
        self.pub_mission = self.create_publisher(String, '/pr0/mission/commande', 10)
        self.pub_au = self.create_publisher(Bool, '/pr0/arret_urgence', QOS_ETAT)
        self.pub_rtk = self.create_publisher(String, '/pr0/rtk/mode', QOS_ETAT)
        self.pub_cmd = self.create_publisher(Twist, '/pr0/cmd_vel', 10)
        self.pub_au.publish(Bool(data=False))
        self.pub_rtk.publish(String(data='fixe'))
        self.create_subscription(String, '/pr0/mission/etat', lambda m: self.maj('mission', m), QOS_ETAT)
        self.create_subscription(String, '/pr0/outil/etat', lambda m: self.maj('outil', m), QOS_ETAT)
        self.create_subscription(String, '/pr0/pilote/etat', lambda m: self.maj('pilote', m), 10)
        self.create_subscription(String, '/pr0/rtk/etat', lambda m: self.maj('rtk', m), QOS_ETAT)
        self.create_subscription(String, '/pr0/mission/evenements', self.sur_evt, 100)
        self.create_subscription(String, '/pr0/carte', self.sur_carte, 5)
        self.create_subscription(String, '/pr0/pulverisations', self.sur_jet, 50)
        self.create_subscription(Odometry, '/pr0/pose', self.sur_pose, 20)
        self.create_subscription(JointState, '/pr0/joint_states', self.sur_joints, 20)
        self.create_subscription(Image, '/pr0/vision/annotee', self.sur_image, 2)
        self.create_subscription(Bool, '/pr0/arret_urgence', lambda m: setattr(self, 'au', bool(m.data)), QOS_ETAT)
        self.create_subscription(String, '/pr0/milieu', self.sur_milieu, 20)
        self.lidar = {}
        self.create_subscription(String, '/pr0/obstacles', self.sur_lidar, 5)
        self.pub_essai = self.create_publisher(String, '/pr0/obstacles/essai', 10)
        self.create_subscription(String, '/pr0/milieu/historique', self.sur_histo_milieu, QOS_ETAT)
        self.create_timer(0.25, self.echantillon)
        self.create_timer(2.0, self.mesurer_rtf)
        self.jumeau = construire_jumeau(self.pkg, self.cran)
        self.champ = construire_champ(self.pkg, self.cran)
        self.decor = construire_decor(self.pkg, self.cran)
        self.verite = os.path.join(self.pkg, 'worlds', f'verite_terrain_{self.cran}.json')

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- abonnements
    def maj(self, champ, m):
        d = charger_json(m)
        if isinstance(d, dict):
            with self.v:
                getattr(self, champ).update(d)

    def sur_evt(self, m):
        d = charger_json(m)
        if isinstance(d, dict):
            d['heure'] = time.strftime('%H:%M:%S')
            with self.v:
                self.evenements.append(d)

    def sur_carte(self, m):
        d = charger_json(m)
        if not isinstance(d, list):
            return
        t = round(self.t(), 1)
        with self.v:
            for p in d:
                anc = self.carte.get(p['id'])
                if anc is None or anc['n'] != p['n']:
                    self.histo[p['id']].append([t, p['jaune'], p['rouge'], p['n'], p['score']])
            self.carte = {p['id']: p for p in d}
            self.version_carte += 1

    def sur_lidar(self, m):
        d = charger_json(m)
        if isinstance(d, dict):
            with self.v:
                self.lidar = d

    def sur_milieu(self, m):
        d = charger_json(m)
        if isinstance(d, dict):
            with self.v:
                self.milieu = d
                r = d.get('risque') or {}
                self.mesures_milieu.append((time.strftime('%Y-%m-%d %H:%M:%S'), d.get('t'), d.get('heure'), d.get('air_t'),
                                            d.get('air_hr'), d.get('sol_hum'), d.get('sol_t'), r.get('niveau'), d.get('scenario')))

    def sur_histo_milieu(self, m):
        d = charger_json(m)
        if isinstance(d, dict):
            with self.v:
                self.histo_milieu = d
                self.version_milieu += 1

    def signe_de_vie(self, qui):
        self.pub_liaison.publish(String(data=json.dumps(dict(vie=True, par=qui))))

    def sur_jet(self, m):
        d = charger_json(m)
        if isinstance(d, dict):
            ml = d.get('ml') or G.DOSE_ML
            with self.v:
                cuve = self.outil.get('cuve_ml')
                self.jets.append(dict(id=d.get('id'), ml=ml, t=round(d.get('t', 0), 1), heure=time.strftime('%H:%M:%S'),
                                      cuve_apres=round(cuve - ml, 1) if cuve is not None else None))

    def sur_pose(self, m):
        p, tw = m.pose.pose, m.twist.twist.linear
        with self.v:
            self.pose = [round(p.position.x, 4), round(p.position.y, 4), round(lacet(p.orientation), 4)]
            self.vitesse = math.hypot(tw.x, tw.y)
            if not self.trajet or math.hypot(self.trajet[-1][0] - self.pose[0], self.trajet[-1][1] - self.pose[1]) > 0.01:
                self.trajet.append(self.pose[:2])

    def sur_joints(self, m):
        with self.v:
            for n, p in zip(m.name, m.position):
                self.joints[n] = round(p, 4)

    def sur_image(self, m):
        now = time.monotonic()
        if now - self.t_img < 0.12:
            return
        self.t_img = now
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding.lower().startswith('rgb'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 84])
        if ok:
            self.jpeg = buf.tobytes()

    def echantillon(self):
        """Télémétrie à 4 Hz : vitesse, écart latéral à l'axe de la passe (en suivi de rang), cuve."""
        with self.v:
            if self.pose is None:
                return
            m = self.mission
            ecart = None
            if m.get('phase') in ('rang', 'analyse', 'traitement', 'sortie') and m.get('y_passe') is not None:
                ecart = round((self.pose[1] - m['y_passe']) * math.cos(m.get('cap_passe') or 0) * 1000, 1)
                if abs(ecart) > 80:       # changement de passe en cours : pas un écart de suivi
                    ecart = None
            self.telem.append([round(self.t(), 2), round(self.vitesse * 1000, 1), ecart, self.outil.get('cuve_ml')])

    def mesurer_rtf(self):
        ref = (time.monotonic(), self.t())
        if self._rtf_ref is not None:
            dw = ref[0] - self._rtf_ref[0]
            if dw > 0:
                self.rtf = round((ref[1] - self._rtf_ref[1]) / dw, 2)
        self._rtf_ref = ref

    # ---------------------------------------------------------------- vues pour le navigateur
    def plan_json(self):
        c = G.CRANS[self.cran]
        return dict(cran=self.cran, nb_rangs=self.plan.nb_rangs, nb_plants=self.plan.nb_plants,
                    inter_rang=self.plan.inter_rang, pas=self.plan.pas, y0=self.plan.y0, x0=self.plan.x0,
                    passes=self.plan.passes(), station=[-0.55, 0.0, 0.0], x_sortie=0.55,
                    voie=G.VOIE, empattement=G.EMPATTEMENT, x_essieu_ar=G.X_ESSIEU_AR, r_roue=G.R_ROUE,
                    cuve_ml=G.CUVE_ML, dose_ml=G.DOSE_ML, course_x=G.COURSE_X, course_y=G.COURSE_Y,
                    cam_x=G.CAM_X, cam_z=c['z_cam'], z_gantry=c['z_gantry'], cam_inclinaison=G.CAM_INCLINAISON, cam_hfov=G.CAM_HFOV,
                    cam_ratio=G.CAM_LARGEUR / G.CAM_HAUTEUR, z_buse=c['z_buse'], h_plante=c['h_plante'],
                    distance_jet=G.DISTANCE_JET, angle_cone=G.ANGLE_CONE_BUSE, v_max=G.V_MAX,
                    braquage_max=G.BRAQUAGE_MAX, angle_pivot=G.ANGLE_PIVOT,
                    plants=[[pid, round(x, 4), round(y, 4)] for pid, x, y in self.plan.positions()])

    def instantane(self, curseurs):
        """État à diffuser à un client, avec les nouveautés depuis ses curseurs (listes incrémentales)."""
        with self.v:
            d = dict(type='etat', t=round(self.t(), 2), rtf=self.rtf, mission=dict(self.mission), outil=dict(self.outil),
                     pilote=dict(self.pilote), rtk=dict(self.rtk), pose=self.pose, vitesse=round(self.vitesse, 4),
                     joints=dict(self.joints), au=self.au, milieu=dict(self.milieu), lidar=dict(self.lidar))
            if curseurs.get('histo_milieu') != self.version_milieu and self.histo_milieu:
                curseurs['histo_milieu'] = self.version_milieu
                d['histo_milieu'] = self.histo_milieu
            for nom, liste in (('evt', self.evenements), ('jets', self.jets), ('trajet', self.trajet), ('telem', self.telem)):
                k = curseurs.get(nom, 0)
                d[nom] = liste[k:]
                curseurs[nom] = len(liste)
            if curseurs.get('carte') != self.version_carte:
                curseurs['carte'] = self.version_carte
                d['carte'] = [[p['id'], p['classe'], p['score'], p['n'], p['jaune'], p['rouge']] for p in self.carte.values()]
        return d

    def plant_json(self, pid):
        with self.v:
            return dict(id=pid, carte=self.carte.get(pid), histo=list(self.histo.get(pid, [])),
                        traite=[j for j in self.jets if j['id'] == pid],
                        vignette=os.path.exists(os.path.join(self.vignettes, f'{pid}.jpg')))

    # ---------------------------------------------------------------- commandes
    def commande_mission(self, action, qui, **extra):
        self.pub_mission.publish(String(data=json.dumps(dict(action=action, par=qui, **extra))))

    def arret_urgence(self, etat):
        self.pub_au.publish(Bool(data=bool(etat)))
        if etat:
            for _ in range(3):
                self.pub_cmd.publish(Twist())

    def teleop(self, v, w):
        m = Twist()
        m.linear.x = float(max(-0.12, min(0.12, v)))
        m.angular.z = float(max(-0.6, min(0.6, w)))
        self.pub_cmd.publish(m)


# ============================================================================================ serveur web
class Base(tornado.web.RequestHandler):
    def initialize(self, app):
        self.a = app

    def set_default_headers(self):
        self.set_header('X-Content-Type-Options', 'nosniff')
        self.set_header('X-Frame-Options', 'DENY')
        self.set_header('Referrer-Policy', 'no-referrer')
        self.set_header('Cache-Control', 'no-store')

    def get_current_user(self):
        return self.a['comptes'].session(self.get_cookie(COOKIE))

    def json(self, d, code=200):
        self.set_status(code)
        self.set_header('Content-Type', 'application/json; charset=utf-8')
        self.finish(json.dumps(d, ensure_ascii=False))

    def corps(self):
        try:
            return json.loads(self.request.body or b'{}')
        except ValueError:
            return {}

    def prepare(self):
        # requêtes d'écriture : même origine et en-tête propre à la console (bloque les formulaires d'autres sites)
        if self.request.method in ('POST', 'PUT', 'DELETE'):
            origine = self.request.headers.get('Origin')
            if self.request.headers.get('X-PR0') != '1' or (origine and origine != self.origine_attendue()):
                self.json(dict(erreur='requête refusée'), 403)

    def origine_attendue(self):
        return f'{self.request.protocol}://{self.request.host}'

    def exiger(self, role=None):
        u = self.current_user
        if not u:
            self.json(dict(erreur='non connecté'), 401)
            return None
        if role == 'operateur' and u['role'] not in ('admin', 'operateur'):
            self.json(dict(erreur='droits insuffisants'), 403)
            return None
        if role == 'admin' and u['role'] != 'admin':
            self.json(dict(erreur='droits insuffisants'), 403)
            return None
        return u


class Page(Base):
    def get(self):
        web = self.a['web']
        if not self.a['comptes'].comptes or not self.current_user:
            self.redirect('/connexion')
            return
        self.set_header('Content-Type', 'text/html; charset=utf-8')
        self.finish(open(os.path.join(web, 'index.html'), 'rb').read())


class PageConnexion(Base):
    def get(self):
        self.set_header('Content-Type', 'text/html; charset=utf-8')
        self.finish(open(os.path.join(self.a['web'], 'connexion.html'), 'rb').read())


class Session(Base):
    def get(self):
        u = self.current_user
        c = self.a['comptes']
        if not u:
            self.json(dict(connecte=False, premier=not c.comptes), 401 if c.comptes else 200)
            return
        self.json(dict(connecte=True, nom=u['nom'], role=u['role'], cran=self.a['noeud'].cran))


class Connexion(Base):
    def post(self):
        c = self.a['comptes']
        ip = self.request.remote_ip
        if c.bloque(ip):
            self.json(dict(erreur='Trop de tentatives : réessayez dans une minute.'), 429)
            return
        d = self.corps()
        nom, mdp = str(d.get('nom', '')).strip().lower(), str(d.get('mdp', ''))
        jeton = c.connecter(nom, mdp, ip)
        if not jeton:
            c.audit(nom or '?', 'connexion_refusee', ip)
            self.json(dict(erreur='Identifiant ou mot de passe incorrect.'), 401)
            return
        self.set_cookie(COOKIE, jeton, httponly=True, samesite='Strict', path='/')
        c.audit(nom, 'connexion', ip)
        self.json(dict(ok=True))


class PremierCompte(Base):
    def post(self):
        c = self.a['comptes']
        if c.comptes:
            self.json(dict(erreur='Un administrateur existe déjà.'), 403)
            return
        d = self.corps()
        nom, mdp = str(d.get('nom', '')).strip().lower(), str(d.get('mdp', ''))
        if not NOM_RE.match(nom):
            self.json(dict(erreur='Identifiant : 3 à 32 caractères (minuscules, chiffres, . _ -).'), 400)
            return
        err = mdp_invalide(mdp, nom)
        if err:
            self.json(dict(erreur=err), 400)
            return
        c.creer(nom, mdp, 'admin')
        c.audit(nom, 'creation_administrateur')
        jeton = c.connecter(nom, mdp, self.request.remote_ip)
        self.set_cookie(COOKIE, jeton, httponly=True, samesite='Strict', path='/')
        self.json(dict(ok=True))


class Deconnexion(Base):
    def post(self):
        u = self.current_user
        if u:
            self.a['comptes'].audit(u['nom'], 'deconnexion')
        self.a['comptes'].sessions.pop(self.get_cookie(COOKIE) or '', None)
        self.clear_cookie(COOKIE, path='/')
        self.json(dict(ok=True))


class MotDePasse(Base):
    def post(self):
        u = self.exiger()
        if not u:
            return
        c, d = self.a['comptes'], self.corps()
        if not verifier_mdp(str(d.get('ancien', '')), c.comptes[u['nom']]['hash']):
            self.json(dict(erreur='Mot de passe actuel incorrect.'), 400)
            return
        err = mdp_invalide(str(d.get('nouveau', '')), u['nom'])
        if err:
            self.json(dict(erreur=err), 400)
            return
        c.comptes[u['nom']]['hash'] = hacher(d['nouveau'])
        c.sauver()
        c.audit(u['nom'], 'mot_de_passe_change')
        self.json(dict(ok=True))


class Utilisateurs(Base):
    def get(self):
        if not self.exiger('admin'):
            return
        c = self.a['comptes']
        actifs = {s['nom'] for s in c.sessions.values()}
        self.json([dict(nom=n, role=v['role'], cree=v['cree'], dernier=v['dernier'], en_ligne=n in actifs)
                   for n, v in sorted(c.comptes.items())])

    def post(self):
        u = self.exiger('admin')
        if not u:
            return
        c, d = self.a['comptes'], self.corps()
        op, nom = d.get('op'), str(d.get('nom', '')).strip().lower()
        if op == 'creer':
            role, mdp = d.get('role'), str(d.get('mdp', ''))
            if not NOM_RE.match(nom) or nom in c.comptes or role not in ROLES:
                self.json(dict(erreur='Identifiant invalide ou déjà pris.'), 400)
                return
            err = mdp_invalide(mdp, nom)
            if err:
                self.json(dict(erreur=err), 400)
                return
            c.creer(nom, mdp, role)
            c.audit(u['nom'], 'utilisateur_cree', f'{nom} ({role})')
        elif nom not in c.comptes:
            self.json(dict(erreur='Compte inconnu.'), 404)
            return
        elif op == 'role':
            role = d.get('role')
            admins = [n for n, v in c.comptes.items() if v['role'] == 'admin']
            if role not in ROLES or (admins == [nom] and role != 'admin'):
                self.json(dict(erreur="Il doit rester au moins un administrateur."), 400)
                return
            c.comptes[nom]['role'] = role
            c.sauver()
            c.audit(u['nom'], 'role_change', f'{nom} -> {role}')
        elif op == 'mdp':
            err = mdp_invalide(str(d.get('mdp', '')), nom)
            if err:
                self.json(dict(erreur=err), 400)
                return
            c.comptes[nom]['hash'] = hacher(d['mdp'])
            c.sauver()
            c.fermer_sessions(nom)
            c.audit(u['nom'], 'mot_de_passe_reinitialise', nom)
        elif op == 'supprimer':
            if nom == u['nom']:
                self.json(dict(erreur='Impossible de supprimer son propre compte.'), 400)
                return
            del c.comptes[nom]
            c.sauver()
            c.fermer_sessions(nom)
            c.audit(u['nom'], 'utilisateur_supprime', nom)
        else:
            self.json(dict(erreur='Opération inconnue.'), 400)
            return
        self.json(dict(ok=True))


class Audit(Base):
    def get(self):
        if self.exiger('admin'):
            self.json(self.a['comptes'].lire_audit())


class Plan(Base):
    def get(self):
        if self.exiger():
            self.json(self.a['noeud'].plan_json())


class Jumeau(Base):
    def get(self, ext):
        if not self.exiger():
            return
        manifeste, binaire = self.a['noeud'].jumeau
        if ext == 'json':
            self.json(manifeste)
        else:
            self.set_header('Content-Type', 'application/octet-stream')
            self.set_header('Cache-Control', 'private, max-age=3600')
            self.finish(binaire)


class Champ(Base):
    """Rosettes du monde Gazebo (forme et pose seulement) et texture de feuille saine."""
    def get(self, quoi):
        if not self.exiger():
            return
        manifeste, binaire = self.a['noeud'].champ
        if quoi == 'json':
            self.json(manifeste)
        elif quoi == 'bin':
            self.set_header('Content-Type', 'application/octet-stream')
            self.set_header('Cache-Control', 'private, max-age=3600')
            self.finish(binaire)
        elif quoi in ('feuille_a.png', 'feuille_b.png'):
            v = quoi[8]
            f = os.path.join(self.a['noeud'].pkg, 'models', f'pr0_betterave_saine_{v}', 'meshes', f'feuille_betterave_saine_{v}.png')
            self.set_header('Content-Type', 'image/png')
            self.set_header('Cache-Control', 'private, max-age=3600')
            self.finish(open(f, 'rb').read())
        else:
            self.send_error(404)


class Decor(Base):
    """Monde Gazebo hors rover et rosettes : manifeste, maillages, textures (liste blanche issue du monde)."""
    def get(self, quoi, rel=None):
        if not self.exiger():
            return
        manifeste, binaire, textures = self.a['noeud'].decor
        if quoi == 'json':
            self.json(manifeste)
            return
        self.set_header('Cache-Control', 'private, max-age=3600')
        if quoi == 'bin':
            self.set_header('Content-Type', 'application/octet-stream')
            self.finish(binaire)
        elif quoi == 'tex' and rel in textures:
            self.set_header('Content-Type', 'image/png' if rel.endswith('.png') else 'image/jpeg')
            self.finish(open(textures[rel], 'rb').read())
        else:
            self.send_error(404)


class Camera(Base):
    def get(self):
        if not self.exiger():
            return
        j = self.a['noeud'].jpeg
        if j is None:
            self.set_status(204)
            self.finish()
            return
        self.set_header('Content-Type', 'image/jpeg')
        self.finish(j)


class Vignette(Base):
    def get(self, pid):
        if not self.exiger():
            return
        f = os.path.join(self.a['noeud'].vignettes, f'{pid}.jpg')
        if not ID_RE.match(pid) or not os.path.exists(f):
            self.set_status(404)
            self.finish()
            return
        self.set_header('Content-Type', 'image/jpeg')
        self.finish(open(f, 'rb').read())


class PlantInfo(Base):
    def get(self, pid):
        if not self.exiger():
            return
        if not ID_RE.match(pid):
            self.json(dict(erreur='identifiant invalide'), 400)
            return
        self.json(self.a['noeud'].plant_json(pid))


class Rapports(Base):
    def get(self, nom=None):
        if not self.exiger():
            return
        if nom is None:
            out = []
            for f in sorted(glob.glob(os.path.join(RAPPORTS, 'bilan_*.json')), reverse=True)[:60]:
                try:
                    r = json.load(open(f))
                except ValueError:
                    continue
                out.append(dict(nom=os.path.basename(f)[:-5], date=r.get('date'), cran=r.get('cran'),
                                traites=r.get('traites'), atteints=r.get('plants_atteints'), rappel=r.get('rappel'),
                                precision=r.get('precision'), erreur_moy=r.get('erreur_jet_moy_mm'),
                                duree=r.get('duree_min'), eau=r.get('eau_ml')))
            self.json(out)
            return
        f = os.path.join(RAPPORTS, nom + '.json')
        if not RAPPORT_RE.match(nom) or not os.path.exists(f):
            self.json(dict(erreur='rapport introuvable'), 404)
            return
        self.json(json.load(open(f)))


class MilieuCsv(Base):
    """Export de toutes les mesures des capteurs du milieu reçues par la console (séparateur « ; », virgule décimale)."""
    def get(self):
        if not self.exiger():
            return
        n = self.a['noeud']
        with n.v:
            lignes = list(n.mesures_milieu)
        sortie = ['date_heure_pc;temps_simule_s;heure_locale;air_temperature_C;air_humidite_pct;sol_humidite_pct;'
                  'sol_temperature_C;risque_cercosporiose;scenario']
        for dh, t, h, at, ah, sh, st, rq, sc in lignes:
            hh = f'{int(h):02d}:{int((h % 1) * 60):02d}:{int((h * 3600) % 60):02d}' if h is not None else ''
            sortie.append(';'.join(str(v).replace('.', ',') if isinstance(v, float) else str(v if v is not None else '')
                                   for v in (dh, t, hh, at, ah, sh, st, rq, sc)))
        self.set_header('Content-Type', 'text/csv; charset=utf-8')
        self.set_header('Content-Disposition', f'attachment; filename="pr0_milieu_{time.strftime("%Y%m%d_%H%M%S")}.csv"')
        self.finish('\ufeff' + '\n'.join(sortie) + '\n')


class RapportMilieu(Base):
    """Mesures du milieu enregistrées pendant une mission (fichier écrit par le nœud bilan)."""
    def get(self, horo):
        if not self.exiger():
            return
        f = os.path.join(RAPPORTS, f'milieu_{horo}.csv')
        if not os.path.exists(f):
            self.json(dict(erreur='mesures introuvables'), 404)
            return
        self.set_header('Content-Type', 'text/csv; charset=utf-8')
        self.set_header('Content-Disposition', f'attachment; filename="pr0_milieu_{horo}.csv"')
        self.finish('\ufeff' + open(f).read())


class Verite(Base):
    """Vérité terrain : révélée seulement une fois la mission terminée (évaluation, jamais pendant la mission)."""
    def get(self):
        if not self.exiger():
            return
        n = self.a['noeud']
        if n.mission.get('phase') != 'terminee':
            self.json(dict(erreur='disponible à la fin de la mission'), 403)
            return
        v = json.load(open(n.verite))
        self.json({p['id']: p['etat'] for p in v['plants']})


class Flux(tornado.websocket.WebSocketHandler):
    clients = set()

    def initialize(self, app):
        self.a = app
        self.curseurs = {}
        self.dernier_teleop = 0.0
        self.audit_teleop = 0.0

    def check_origin(self, origin):
        return origin == f'{self.request.protocol}://{self.request.host}'

    def get_current_user(self):
        return self.a['comptes'].session(self.get_cookie(COOKIE))

    def open(self):
        if not self.current_user:
            self.close(4001, 'non connecté')
            return
        Flux.clients.add(self)

    def on_close(self):
        Flux.clients.discard(self)

    def envoyer(self):
        try:
            self.write_message(json.dumps(self.a['noeud'].instantane(self.curseurs), separators=(',', ':')))
        except tornado.websocket.WebSocketClosedError:
            Flux.clients.discard(self)

    def on_message(self, brut):
        u = self.a['comptes'].session(self.get_cookie(COOKIE))
        if not u:
            self.close(4001, 'session expirée')
            return
        try:
            d = json.loads(brut)
        except ValueError:
            return
        n, c = self.a['noeud'], self.a['comptes']
        a = d.get('action')
        operateur = u['role'] in ('admin', 'operateur')
        if a == 'ping':
            self.write_message(json.dumps(dict(type='pong', id=d.get('id'))))
            return
        if a == 'vie':
            if u['role'] in ('admin', 'operateur'):
                n.signe_de_vie(u['nom'])
            return
        if a == 'au':
            if d.get('etat'):
                n.arret_urgence(True)
                c.audit(u['nom'], 'ARRET_URGENCE')
            elif operateur:
                n.arret_urgence(False)
                c.audit(u['nom'], 'arret_urgence_rearme')
            else:
                self.refus('Seul un opérateur peut réarmer l\'arrêt d\'urgence.')
            return
        if not operateur:
            self.refus('Compte observateur : lecture seule.')
            return
        if a == 'mission' and d.get('op') in ('demarrer', 'pause', 'reprendre', 'retour_station', 'remplir'):
            n.commande_mission(d['op'], u['nom'])
            c.audit(u['nom'], 'mission', d['op'])
        elif a == 'traiter' and isinstance(d.get('id'), str) and ID_RE.match(d['id']):
            n.commande_mission('traiter', u['nom'], id=d['id'])
            c.audit(u['nom'], 'traitement_manuel', d['id'])
        elif a == 'rtk' and d.get('mode') in ('fixe', 'flottant', 'perte'):
            n.pub_rtk.publish(String(data=d['mode']))
            c.audit(u['nom'], 'scenario_rtk', d['mode'])
        elif a == 'obstacle' and (d.get('op') == 'retirer' or d.get('type') in ('personne', 'caisse')):
            op = 'retirer' if d.get('op') == 'retirer' else 'placer'
            n.pub_essai.publish(String(data=json.dumps(dict(action=op, type=d.get('type')))))
            c.audit(u['nom'], 'obstacle_essai', op if op == 'retirer' else d['type'])
        elif a == 'meteo' and d.get('scenario') in ('sec', 'chaud', 'humide'):
            n.pub_meteo.publish(String(data=d['scenario']))
            c.audit(u['nom'], 'scenario_meteo', d['scenario'])
        elif a == 'teleop':
            phase = n.mission.get('phase', 'attente')
            if n.au or phase not in PHASES_LIBRES:
                self.refus('Téléopération possible seulement robot à l\'arrêt (attente, pause, station, fin).')
                return
            maintenant = time.monotonic()
            if maintenant - self.dernier_teleop < 0.04:
                return
            self.dernier_teleop = maintenant
            try:
                n.teleop(float(d.get('v', 0)), float(d.get('w', 0)))
            except (TypeError, ValueError):
                return
            if maintenant - self.audit_teleop > 10:
                self.audit_teleop = maintenant
                c.audit(u['nom'], 'teleoperation')

    def refus(self, texte):
        self.write_message(json.dumps(dict(type='refus', texte=texte)))


class Statique(tornado.web.StaticFileHandler):
    """Fichiers de l'interface : revalidés à chaque chargement (une mise à jour est vue immédiatement)."""
    def compute_etag(self):
        # Tornado garde par défaut le hachage du premier chargement pour toute la vie du processus :
        # un fichier modifié serait alors resservi en « 304 ». On suit la date et la taille réelles.
        if not getattr(self, 'absolute_path', None):
            return None
        st = os.stat(self.absolute_path)
        return f'"{st.st_mtime_ns:x}-{st.st_size:x}"'

    def set_extra_headers(self, path):
        self.set_header('Cache-Control', 'no-cache')
        self.set_header('X-Content-Type-Options', 'nosniff')


def serveur(noeud, comptes):
    asyncio.set_event_loop(asyncio.new_event_loop())
    web = os.path.dirname(os.path.realpath(os.path.join(noeud.pkg, 'web', 'console', 'index.html')))
    app = dict(noeud=noeud, comptes=comptes, web=web)
    a = dict(app=app)
    routes = [
        (r'/', Page, a), (r'/connexion', PageConnexion, a),
        (r'/api/session', Session, a), (r'/api/connexion', Connexion, a), (r'/api/premier_compte', PremierCompte, a),
        (r'/api/deconnexion', Deconnexion, a), (r'/api/mot_de_passe', MotDePasse, a),
        (r'/api/utilisateurs', Utilisateurs, a), (r'/api/audit', Audit, a), (r'/api/plan', Plan, a),
        (r'/api/jumeau\.(json|bin)', Jumeau, a), (r'/api/champ/(json|bin|feuille_[ab]\.png)', Champ, a),
        (r'/api/decor/(json|bin)', Decor, a), (r'/api/decor/(tex)/([A-Za-z0-9_/.-]+)', Decor, a), (r'/api/camera\.jpg', Camera, a),
        (r'/api/vignette/([a-z0-9_]+)\.jpg', Vignette, a), (r'/api/plant/([a-z0-9_]+)', PlantInfo, a),
        (r'/api/rapports', Rapports, a), (r'/api/rapports/([a-z0-9_]+)', Rapports, a), (r'/api/verite', Verite, a),
        (r'/api/milieu\.csv', MilieuCsv, a), (r'/api/rapports/milieu_(\d{8}_\d{6})\.csv', RapportMilieu, a),
        (r'/ws', Flux, a),
        (r'/static/(.*)', Statique, dict(path=web)),
    ]
    application = tornado.web.Application(routes, compress_response=True, websocket_ping_interval=10)
    application.listen(noeud.port, address='127.0.0.1')

    def diffuser():
        for c in list(Flux.clients):
            c.envoyer()
    tornado.ioloop.PeriodicCallback(diffuser, 100).start()
    tornado.ioloop.IOLoop.current().start()


def main():
    rclpy.init()
    n = Console()
    comptes = Comptes()
    threading.Thread(target=serveur, args=(n, comptes), daemon=True).start()
    if comptes.comptes:
        n.get_logger().info(f'centre de commande : http://127.0.0.1:{n.port}')
    else:
        n.get_logger().info(f'centre de commande : http://127.0.0.1:{n.port} (premier lancement : créez le compte '
                            f'administrateur dans le navigateur)')
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
