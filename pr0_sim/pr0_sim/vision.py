"""Vision du PR0 : repère les rosettes atteintes de cercosporiose avec la caméra SC0874 Wide.

Principe (rover seul, sans drone) :
  1. chaque image est associée à la pose GNSS RTK du même instant (tampon de poses) ;
  2. chaque rosette du plan de semis visible dans l'image est projetée dans l'image (modèle sténopé, caméra
     calibrée et dédistordue : 102° x 67°, axe incliné de 25°) au niveau du sommet du feuillage ;
  3. on mesure, dans un disque de ~2 cm autour du cœur de la rosette, la part de feuillage jauni (malade) et
     de taches brun-rouge sur feuillage vert (début d'infection), en HSV ;
  4. en parallèle, chaque pixel de feuillage (rayons à moins de 45° de la verticale, pour limiter la parallaxe)
     est reprojeté au sommet du couvert et attribué à la rosette la plus proche du plan de semis : cela sépare
     les feuillages qui se chevauchent d'un plant à l'autre ;
  5. les mesures s'accumulent pendant que le robot avance (chaque plant est vu des dizaines de fois) : la
     décision porte sur la somme « disque + cellule » (seuils réglés sur la piste).
Sorties : /pr0/carte (JSON : état estimé de chaque plant observé), /pr0/vision/annotee (image annotée),
vignettes : meilleure vue de chaque rosette (la plus proche du nadir), en JPEG dans le dossier « vignettes »
(lu par la console pour l'inspecteur de plant).
"""
import collections
import json
import math
import os
import shutil

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from . import geometrie as G
from .commun import PlanSemis, lacet, charger_json

# Teintes OpenCV (0-180) des textures de betterave du projet
JAUNE = ((17, 95, 70), (38, 255, 255))         # feuillage jauni / nécrosé (cercosporiose avancée)
ROUGE_1 = ((0, 110, 50), (9, 255, 230))        # taches brun-rouge (début d'infection)
ROUGE_2 = ((170, 110, 50), (180, 255, 230))
VERT = ((39, 60, 30), (90, 255, 255))


class Vision(Node):
    def __init__(self):
        super().__init__('vision')
        self.cran = self.declare_parameter('cran', 'T3').value
        # mesures relevées sur T3 et T1 (disque + cellule) : jaune malades >= 0,54 / autres <= 0,26 ;
        # brun-rouge début >= 0,0080 / sains <= 0,0099 (sains collés à un foyer fort) -> zone grise traitée par voisinage
        self.seuil_jaune = self.declare_parameter('seuil_malade', 0.44).value
        self.pic_jaune = {}         # index de cellule -> pic de la part de jaune cumulée
        # début : part brun-rouge >= 0,012 -> décision immédiate ; entre 0,006 et 0,012 (zone grise, où tombent aussi les
        # plants sains voisins d'un foyer fort) -> début seulement si la rosette domine ses deux voisins de rang
        self.seuil_rouge = self.declare_parameter('seuil_debut', 0.012).value
        self.seuil_rouge_local = self.declare_parameter('seuil_debut_local', 0.006).value
        self.rayon = self.declare_parameter('rayon_coeur', 0.020).value
        self.semis = PlanSemis.depuis_parametres(self)
        c = G.CRANS[self.cran]
        self.z_cam = c['z_cam']
        self.z_echant = 0.85 * c['h_plante']
        self.tangage = math.pi / 2 + G.CAM_INCLINAISON
        self.f = (G.CAM_LARGEUR / 2) / math.tan(G.CAM_HFOV / 2)
        self.poses = collections.deque(maxlen=200)
        self.obs = {}               # id -> [n, somme_jaune, somme_rouge, somme_vert, x, y, index cellule]
        self.traites = set()
        self.publie = {}            # id -> dernière (classe, score) de foyer publiée sur la carte
        self.decisions = {}         # id -> (classe, score) au moment du traitement : un plant traité reste un foyer sur la carte
        self.plants = list(self.semis.positions())
        self.pub_carte = self.create_publisher(String, '/pr0/carte', 10)
        self.pub_img = self.create_publisher(Image, '/pr0/vision/annotee', 2)
        self.create_subscription(Odometry, '/pr0/pose', lambda m: self.poses.append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
             lacet(m.pose.pose.orientation))), 50)
        self.create_subscription(Image, '/pr0/camera/image_raw', self.sur_image, 2)
        self.create_subscription(String, '/pr0/pulverisations', self.sur_pulv, 50)
        self.create_timer(0.5, self.publier_carte)
        self.nb_images = 0
        self.dossier = self.declare_parameter('vignettes', '/tmp/pr0_vignettes').value
        shutil.rmtree(self.dossier, ignore_errors=True)
        os.makedirs(self.dossier, exist_ok=True)
        self.meilleure_vue = {}      # id -> distance (px) au point de l'image le plus proche du nadir

    def sur_pulv(self, m):
        d = charger_json(m)
        if d and d.get('id'):
            self.traites.add(d['id'])
            # la mission a décidé sur une carte publiée avant le jet (approche du portique) : on fige la dernière classe
            # de foyer publiée pour ce plant
            if d['id'] in self.publie:
                self.decisions[d['id']] = self.publie[d['id']]

    def pose_a(self, t):
        if not self.poses:
            return None
        meilleure = min(self.poses, key=lambda p: abs(p[0] - t))
        return meilleure if abs(meilleure[0] - t) < 0.15 else None

    def projeter(self, pts, pose):
        """Pixels (u, v) et profondeur des points monde pts (N x 3) pour la pose robot donnée."""
        _, rx, ry, psi = pose
        cz, sz = math.cos(psi), math.sin(psi)
        cy_, sy_ = math.cos(self.tangage), math.sin(self.tangage)
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        Ry = np.array([[cy_, 0, sy_], [0, 1, 0], [-sy_, 0, cy_]])
        R = Rz @ Ry                                      # monde <- caméra (X avant, Y gauche, Z haut)
        cam = np.array([rx + cz * G.CAM_X, ry + sz * G.CAM_X, self.z_cam])
        pc = (pts - cam) @ R                             # = R^T (p - cam)
        u = G.CAM_LARGEUR / 2 - self.f * pc[:, 1] / pc[:, 0]
        v = G.CAM_HAUTEUR / 2 - self.f * pc[:, 2] / pc[:, 0]
        return u, v, pc[:, 0]

    def sur_image(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pose = self.pose_a(t)
        if pose is None:
            return
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith('rgb') else img.copy()
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        jaune = cv2.inRange(hsv, *JAUNE)
        rouge = cv2.bitwise_or(cv2.inRange(hsv, *ROUGE_1), cv2.inRange(hsv, *ROUGE_2))
        vert = cv2.inRange(hsv, *VERT)
        _, rx, ry, _ = pose
        proches = [(i, x, y) for i, x, y in self.plants if abs(x - rx) < 0.6 and abs(y - ry) < 0.6]
        if not proches:
            return
        self.attribuer(pose, jaune, rouge, vert)
        pts = np.array([[x, y, self.z_echant] for _, x, y in proches])
        u, v, prof = self.projeter(pts, pose)
        vus = []
        H, W = m.height, m.width
        for (pid, x, y), uu, vv, pr in zip(proches, u, v, prof):
            if pr <= 0.05:
                continue
            r = max(4, int(self.f * self.rayon / pr))
            if not (r <= uu < W - r and r <= vv < H - r):
                continue
            ui, vi = int(uu), int(vv)
            masque = np.zeros((2 * r + 1, 2 * r + 1), np.uint8)
            cv2.circle(masque, (r, r), r, 255, -1)
            n = cv2.countNonZero(masque)
            sl = (slice(vi - r, vi + r + 1), slice(ui - r, ui + r + 1))
            fj = cv2.countNonZero(cv2.bitwise_and(jaune[sl], masque)) / n
            fr = cv2.countNonZero(cv2.bitwise_and(rouge[sl], masque)) / n
            fv = cv2.countNonZero(cv2.bitwise_and(vert[sl], masque)) / n
            if pid not in self.obs:
                r_, i_ = int(pid[1:pid.index('_')]), int(pid[pid.index('_p') + 2:])
                self.obs[pid] = [0, 0.0, 0.0, 0.0, x, y, r_ * self.semis.nb_plants + i_]
            o = self.obs[pid]
            o[0] += 1; o[1] += fj; o[2] += fr; o[3] += fv
            vus.append((pid, ui, vi, r))
            self.vignette(bgr, pid, ui, vi, pr)
        self.nb_images += 1
        if self.nb_images % 2 == 0:
            self.annoter(bgr, vus, m)

    def vignette(self, bgr, pid, u, v, prof):
        """Garde la vue la plus verticale de la rosette (moins de parallaxe, feuillage vu de dessus)."""
        if not hasattr(self, 'nadir'):
            # pixel vu à la verticale de la caméra : axe optique incliné de 25° -> nadir décalé vers le haut
            self.nadir = (G.CAM_LARGEUR / 2, G.CAM_HAUTEUR / 2 - self.f * math.tan(G.CAM_INCLINAISON))
        d = math.hypot(u - self.nadir[0], v - self.nadir[1])
        if d >= self.meilleure_vue.get(pid, 1e9) - 4:
            return
        demi = int(self.f * 0.085 / max(prof, 0.05))          # rosette Ø 150 mm + marge
        H, W = bgr.shape[:2]
        x0, y0, x1, y1 = u - demi, v - demi, u + demi, v + demi
        if x0 < 0 or y0 < 0 or x1 > W or y1 > H or demi < 12:
            return
        self.meilleure_vue[pid] = d
        img = cv2.resize(bgr[y0:y1, x0:x1], (192, 192), interpolation=cv2.INTER_AREA)
        tmp = os.path.join(self.dossier, f'.{pid}.jpg')
        cv2.imwrite(tmp, img, [cv2.IMWRITE_JPEG_QUALITY, 88])
        os.replace(tmp, os.path.join(self.dossier, f'{pid}.jpg'))

    def attribuer(self, pose, jaune, rouge, vert, sous_ech=2, angle_max=math.radians(45)):
        """Chaque pixel de feuillage est reprojeté au sommet du couvert et attribué à la rosette du plan de semis
        la plus proche (cellule 150 x 67 mm) : on compte, par plant, pixels verts / jaunes / brun-rouge."""
        if not hasattr(self, 'rayons'):
            H, W = jaune.shape
            vs, us = np.mgrid[0:H:sous_ech, 0:W:sous_ech]
            # direction des rayons dans le repère caméra (X avant, Y gauche, Z haut)
            d = np.stack([np.full(us.shape, self.f), G.CAM_LARGEUR / 2 - us, G.CAM_HAUTEUR / 2 - vs], -1).reshape(-1, 3)
            self.rayons = d / np.linalg.norm(d, axis=1, keepdims=True)
            self.pix = (vs.ravel(), us.ravel())
        _, rx, ry, psi = pose
        cz, sz = math.cos(psi), math.sin(psi)
        cy_, sy_ = math.cos(self.tangage), math.sin(self.tangage)
        R = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy_, 0, sy_], [0, 1, 0], [-sy_, 0, cy_]])
        dw = self.rayons @ R.T
        ok = dw[:, 2] < -math.cos(angle_max)               # rayons assez proches de la verticale (parallaxe)
        cam = np.array([rx + cz * G.CAM_X, ry + sz * G.CAM_X, self.z_cam])
        k = (self.z_echant - cam[2]) / dw[ok, 2]
        px, py = cam[0] + k * dw[ok, 0], cam[1] + k * dw[ok, 1]
        s = self.semis
        ir = np.rint((py - s.y0) / s.inter_rang).astype(int)
        ip = np.rint((px - s.x0) / s.pas).astype(int)
        dans = (ir >= 0) & (ir < s.nb_rangs) & (ip >= 0) & (ip < s.nb_plants)
        idx = (ir * s.nb_plants + ip)[dans]
        vs, us = self.pix[0][ok][dans], self.pix[1][ok][dans]
        n = s.nb_rangs * s.nb_plants
        if not hasattr(self, 'cellules'):
            self.cellules = np.zeros((n, 3))
        for col, m in enumerate((vert, jaune, rouge)):
            self.cellules[:, col] += np.bincount(idx, weights=(m[vs, us] > 0).astype(float), minlength=n)

    def mesures(self, o):
        """(part jaune, part brun-rouge) : disque au cœur de la rosette + cellule du plan de semis, additionnés."""
        n = o[0]
        dj, dr = o[1] / n, o[2] / n
        cj = cr = 0.0
        tot = 0
        if hasattr(self, 'cellules') and o[6] is not None:
            v, j, r = self.cellules[o[6]]
            tot = v + j + r
            if tot > 0:
                cj, cr = j / tot, r / tot
        return dj + cj, dr + cr, tot

    def maximum_local(self, o, sr):
        """Les taches d'un début d'infection sont centrées sur leur plant : une partie de leurs pixels déborde sur les
        cellules voisines du rang (feuilles qui se chevauchent), qui en reçoivent moins. Un plant dont la part brun-rouge
        dépasse d'un facteur 1,4 celle de ses deux voisins de rang est donc la source. Un voisin pas encore observé
        3 fois empêche de conclure (la caméra voit devant le portique : le voisin aval est vu avant le traitement).
        Un voisin malade n'est pas pris en compte : un début d'infection à côté d'un plant malade est le cas attendu."""
        r, i = divmod(o[6], self.semis.nb_plants)
        for j in (i - 1, i + 1):
            if not 0 <= j < self.semis.nb_plants:
                continue                                   # bout de rang : pas de voisin de ce côté
            v = self.obs.get(f'r{r}_p{j:02d}')
            if v is None or v[0] < 3:
                return False
            vj, vr, _ = self.mesures(v)
            if max(vj, self.pic_jaune.get(v[6], 0.0)) >= self.seuil_jaune:
                continue                                   # voisin malade : son brun-rouge vient de la nécrose, déjà diagnostiquée
            if vr * 1.4 > sr:
                return False
        return True

    def classe(self, o):
        if o[0] < 3:
            return 'inconnu', 0.0
        sj, sr, tot = self.mesures(o)
        if tot < 150:
            return 'inconnu', 0.0
        # le jaune est surtout visible de loin (feuilles externes vues de biais) : la moyenne cumulée baisse quand le plant
        # passe sous la caméra. On retient donc le pic de cette moyenne (au moins 5 vues) : sur T3, sains et débuts
        # culminent à 0,33 au plus, les malades à 0,55 au moins ; seuil au milieu, 0,44.
        if o[0] >= 5:
            self.pic_jaune[o[6]] = max(self.pic_jaune.get(o[6], 0.0), sj)
        pj = max(sj, self.pic_jaune.get(o[6], 0.0))
        if pj >= self.seuil_jaune:
            return 'malade', min(0.99, 0.5 + pj / 2)
        if sr >= self.seuil_rouge or (sr >= self.seuil_rouge_local and self.maximum_local(o, sr)):
            return 'debut', min(0.95, 0.5 + 20 * max(sr, 0.010))
        return 'saine', max(0.5, 1.0 - sj - 20 * sr)

    def classe_carte(self, pid, o):
        """Classe publiée : la décision qui a déclenché le traitement est conservée. Après le jet, le plant est vu de
        biais puis masqué par le portique : ces vues tardives diluent les mesures sans apporter d'information nouvelle."""
        c = self.classe(o)
        return self.decisions.get(pid, c) if c[0] == 'saine' else c

    def publier_carte(self):
        carte = []
        for pid, o in self.obs.items():
            c, score = self.classe_carte(pid, o)
            if c in ('malade', 'debut'):
                self.publie[pid] = (c, score)
            sj, sr, tot = self.mesures(o)
            carte.append(dict(id=pid, x=round(o[4], 4), y=round(o[5], 4), classe=c, score=round(score, 2), n=o[0],
                              jaune=round(sj, 3), rouge=round(sr, 4), pixels=int(tot)))
        self.pub_carte.publish(String(data=json.dumps(carte)))

    def annoter(self, bgr, vus, m):
        out = bgr.copy()
        couleurs = {'malade': (40, 40, 235), 'debut': (20, 150, 250), 'saine': (90, 200, 90), 'inconnu': (200, 200, 200)}
        nb = collections.Counter()
        for pid, u, v, r in vus:
            c, _ = self.classe_carte(pid, self.obs[pid])
            nb[c] += 1
            col = couleurs[c]
            if pid in self.traites:
                cv2.circle(out, (u, v), r + 6, (255, 160, 30), -1, cv2.LINE_AA)
            cv2.circle(out, (u, v), r + 6, col, 3 if c in ('malade', 'debut') else 1, cv2.LINE_AA)
        out = cv2.resize(out, (640, 360), interpolation=cv2.INTER_AREA)
        cv2.rectangle(out, (0, 0), (640, 24), (40, 60, 30), -1)
        txt = f"PR0 . SC0874 Wide . {nb['malade']} malade(s)  {nb['debut']} debut(s)  {nb['saine']} sain(s) dans le champ"
        cv2.putText(out, txt, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
        im = Image()
        im.header = m.header
        im.height, im.width, im.encoding, im.step = 360, 640, 'rgb8', 640 * 3
        im.data = cv2.cvtColor(out, cv2.COLOR_BGR2RGB).tobytes()
        self.pub_img.publish(im)


def main():
    rclpy.init()
    n = Vision()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
