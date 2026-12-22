"""Bilan de mission du PR0 : compare les traitements à la vérité terrain du monde Gazebo.

Seul ce nœud lit la vérité terrain (worlds/verite_terrain_<cran>.json) et la pose exacte du robot : il mesure,
au moment de chaque jet, la position réelle de la pointe de buse et son écart au centre de la rosette visée.
À la fin de la mission (ou à l'arrêt du nœud), il écrit ~/pr0_rapports/bilan_<date>.json et .txt, ainsi que
milieu_<date>.csv : toutes les mesures des capteurs du milieu reçues pendant la mission (2 par seconde).
"""
import datetime
import json
import math
import os

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from . import geometrie as G
from .commun import QOS_ETAT, charger_json, lacet, vers_repere_monde


class Bilan(Node):
    def __init__(self):
        super().__init__('bilan')
        self.cran = self.declare_parameter('cran', 'T3').value
        chemin = self.declare_parameter('verite', '').value
        self.verite = json.load(open(chemin))
        self.plants = {p['id']: p for p in self.verite['plants']}
        self.pose = None
        self.portique = [0.0, 0.0]
        self.jets = []
        self.carte = {}
        self.fini = False
        self.milieu = []             # mesures des capteurs du milieu pendant la mission
        self.en_mission = False
        self.create_subscription(String, '/pr0/milieu', self.sur_milieu, 20)
        self.create_subscription(Odometry, '/pr0/odom_verite', self.sur_pose, 20)
        self.create_subscription(JointState, '/pr0/joint_states', self.sur_joints, 20)
        self.create_subscription(String, '/pr0/pulverisations', self.sur_jet, 50)
        self.create_subscription(String, '/pr0/carte', self.sur_carte, 5)
        self.create_subscription(String, '/pr0/mission/etat', self.sur_etat, QOS_ETAT)

    def sur_pose(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, lacet(m.pose.pose.orientation))

    def sur_joints(self, m):
        for n, p in zip(m.name, m.position):
            if n == 'joint_gantry_x':
                self.portique[0] = p
            elif n == 'joint_carriage_y':
                self.portique[1] = p

    def sur_carte(self, m):
        d = charger_json(m)
        if d is not None:
            self.carte = {p['id']: p for p in d}

    def sur_jet(self, m):
        d = charger_json(m)
        if not d or self.pose is None:
            return
        bx, by = vers_repere_monde(self.portique[0], self.portique[1], *self.pose)
        p = self.plants.get(d.get('id'))
        err = math.hypot(bx - p['x'], by - p['y']) if p else None
        # plant réellement touché : le plus proche du point d'impact
        proche = min(self.plants.values(), key=lambda q: math.hypot(q['x'] - bx, q['y'] - by))
        self.jets.append(dict(id=d.get('id'), etat_reel=p['etat'] if p else None, x_buse=round(bx, 4), y_buse=round(by, 4),
                              erreur_mm=round(err * 1000, 1) if err is not None else None, plant_touche=proche['id'],
                              ml=d.get('ml'), t=round(d.get('t', 0), 2)))

    def sur_milieu(self, m):
        d = charger_json(m)
        if d and self.en_mission:
            r = d.get('risque') or {}
            self.milieu.append([d.get('t'), d.get('heure'), d.get('air_t'), d.get('air_hr'), d.get('sol_hum'), d.get('sol_t'),
                                r.get('niveau'), d.get('scenario')])

    def sur_etat(self, m):
        d = charger_json(m)
        if not d:
            return
        actif = d.get('phase') not in ('attente', 'station', 'terminee', None)
        if actif and not self.en_mission and d.get('phase') != 'retour':
            self.milieu = []                   # nouvelle mission : nouvelles mesures
        self.en_mission = actif or (self.en_mission and d.get('phase') != 'terminee')
        if d.get('phase') == 'terminee' and not self.fini:
            self.fini = True
            self.ecrire(d)
        elif d.get('phase') not in ('terminee', None):
            self.fini = False                  # nouvelle mission lancée depuis la console : nouveau rapport à la fin

    def ecrire(self, etat=None):
        atteints = {i for i, p in self.plants.items() if p['etat'] != 'saine'}
        traites = {j['id'] for j in self.jets}
        vp = atteints & traites
        fp = traites - atteints
        fn = atteints - traites
        erreurs = [j['erreur_mm'] for j in self.jets if j['erreur_mm'] is not None]
        hors_cible = [j for j in self.jets if j['plant_touche'] != j['id']]
        # qualité de la vision seule (sur les plants observés)
        vis = dict(vp=0, fp=0, fn=0, vn=0)
        for pid, c in self.carte.items():
            reel = self.plants[pid]['etat'] != 'saine'
            estime = c['classe'] in ('malade', 'debut')
            vis['vp' if reel and estime else 'fn' if reel else 'fp' if estime else 'vn'] += 1
        par_classe = {}
        for e in ('malade', 'debut'):
            tot = [i for i in atteints if self.plants[i]['etat'] == e]
            par_classe[e] = dict(total=len(tot), traites=sum(1 for i in tot if i in traites))
        r = dict(
            date=datetime.datetime.now().isoformat(timespec='seconds'), cran=self.cran,
            plants=len(self.plants), plants_atteints=len(atteints), par_classe=par_classe,
            traites=len(traites), vrais_positifs=len(vp), faux_positifs=sorted(fp), oublis=sorted(fn),
            rappel=round(len(vp) / len(atteints), 3) if atteints else None,
            precision=round(len(vp) / len(traites), 3) if traites else None,
            erreur_jet_moy_mm=round(sum(erreurs) / len(erreurs), 1) if erreurs else None,
            erreur_jet_max_mm=max(erreurs) if erreurs else None,
            jets_hors_cible=len(hors_cible), eau_ml=round(sum(j['ml'] or 0 for j in self.jets), 1),
            duree_min=round(etat['duree_s'] / 60, 2) if etat and etat.get('duree_s') else None,
            vision=vis, jets=self.jets)
        d = os.path.expanduser(os.environ.get('PR0_RAPPORTS', '~/pr0_rapports'))
        os.makedirs(d, exist_ok=True)
        horo = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        nom = os.path.join(d, 'bilan_' + horo)
        r['milieu'] = self.resume_milieu()
        if self.milieu:
            r['milieu']['fichier'] = f'milieu_{horo}.csv'
            with open(os.path.join(d, f'milieu_{horo}.csv'), 'w') as f:
                f.write('temps_simule_s;heure_locale;air_temperature_C;air_humidite_pct;sol_humidite_pct;sol_temperature_C;risque;scenario\n')
                for t, h, at, ah, sh, st, rq, sc in self.milieu:
                    hh = f'{int(h):02d}:{int(round((h % 1) * 60)) % 60:02d}' if h is not None else ''
                    f.write(f'{t};{hh};{at};{ah};{sh};{st};{rq};{sc}\n'.replace('.', ','))
        json.dump(r, open(nom + '.json', 'w'), indent=1, ensure_ascii=False)
        lignes = [
            f"BILAN MISSION PR0 (cran {self.cran}) - {r['date']}",
            f"Plants atteints : {len(atteints)} ({par_classe['malade']['total']} malades, {par_classe['debut']['total']} début)",
            f"Traités : {len(traites)}  |  bons : {len(vp)}  |  faux positifs : {len(fp)}  |  oublis : {len(fn)}",
            f"  malades traités {par_classe['malade']['traites']}/{par_classe['malade']['total']}, "
            f"début traités {par_classe['debut']['traites']}/{par_classe['debut']['total']}",
            f"Rappel : {r['rappel']}  |  précision : {r['precision']}",
            f"Erreur de jet : moyenne {r['erreur_jet_moy_mm']} mm, max {r['erreur_jet_max_mm']} mm "
            f"(empreinte Ø ~117 mm, rosette Ø 150 mm)  |  jets sur un autre plant : {len(hors_cible)}",
            f"Eau : {r['eau_ml']} mL sur {G.CUVE_ML:.0f} mL  |  durée : {r['duree_min']} min",
            f"Vision (plants observés) : {vis}",
        ]
        mi = r['milieu']
        if mi:
            lignes.append(f"Milieu ({mi['mesures']} mesures, {mi['scenario']}) : air {mi['air_t'][0]} à {mi['air_t'][2]} °C, "
                          f"{mi['air_hr'][0]} à {mi['air_hr'][2]} % HR ; sol {mi['sol_hum'][0]} à {mi['sol_hum'][2]} % ; "
                          f"risque cercosporiose en fin de mission : {mi['risque_fin']}")
        open(nom + '.txt', 'w').write('\n'.join(lignes) + '\n')
        for l in lignes:
            self.get_logger().info(l)
        self.get_logger().info(f'rapport écrit : {nom}.json')

    def resume_milieu(self):
        if not self.milieu:
            return None
        col = lambda i: [v[i] for v in self.milieu if v[i] is not None]
        mmm = lambda v: [round(min(v), 1), round(sum(v) / len(v), 1), round(max(v), 1)] if v else None
        niveaux = col(6)
        return dict(mesures=len(self.milieu), scenario=self.milieu[-1][7], duree_s=round(self.milieu[-1][0] - self.milieu[0][0], 1),
                    air_t=mmm(col(2)), air_hr=mmm(col(3)), sol_hum=mmm(col(4)), sol_t=mmm(col(5)),
                    risque_fin=niveaux[-1] if niveaux else None,
                    risque_max=max(niveaux, key=['faible', 'modere', 'eleve'].index) if niveaux else None)


def main():
    rclpy.init()
    n = Bilan()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        if not n.fini and n.jets:
            n.ecrire()


if __name__ == '__main__':
    main()
