"""Outil de traitement du PR0 : portique CoreXY (SA08 + SA09) et pompe 12 V ON/OFF (Points 6 et 7).

Commandes sur /pr0/outil/commande (texte JSON, champ « seq » renvoyé dans l'état quand l'action est finie) :
  {"seq": 3, "action": "viser", "x": 0.05, "y": -0.12}    -> buse au-dessus du point (repère robot, m)
  {"seq": 4, "action": "pulveriser", "ml": 3.0, "id": "r1_p07"}
  {"seq": 5, "action": "repos"}                           -> chariot au centre
  {"seq": 6, "action": "remplir"}                         -> cuve pleine (à la station)
Arrêt d'urgence (/pr0/arret_urgence) : pompe coupée sur-le-champ, portique figé, commandes refusées.
État sur /pr0/outil/etat : position, angles des 2 NEMA 17 (transformation CoreXY), cuve restante, seq terminé.

Le portique est simulé par 2 liaisons prismatiques en série (arbre URDF sans boucle de courroie) ; les angles
moteurs sont reconstruits par la cinématique CoreXY : θA = (x + y) / r, θB = (x − y) / r (poulie GT2 20 dents).
La pompe n'a pas d'électrovanne : la dose est réglée par la durée d'impulsion (débit + latence calibrés au banc).
Pendant le jet, un cône d'eau est affiché sous la buse ; une trace bleue reste ensuite sur la rosette.
"""
import json
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity
from ros_gz_interfaces.msg import Entity

from . import geometrie as G
from .commun import borne, charger_json, lacet, vers_repere_monde, QOS_ETAT

R_POULIE_GT2 = 20 * 0.002 / (2 * math.pi)       # 20 dents, pas 2 mm -> 6,37 mm
TOLERANCE = 0.0015                               # 1,5 mm


class Outil(Node):
    def __init__(self):
        super().__init__('outil')
        self.cran = self.declare_parameter('cran', 'T3').value
        self.monde = self.declare_parameter('monde', 'parcelle_pr0').value
        self.visuels = self.declare_parameter('visuels', True).value
        self.c = G.CRANS[self.cran]
        self.pub_x = self.create_publisher(Float64, '/pr0/cmd/joint_gantry_x', 10)
        self.pub_y = self.create_publisher(Float64, '/pr0/cmd/joint_carriage_y', 10)
        self.pub_etat = self.create_publisher(String, '/pr0/outil/etat', QOS_ETAT)
        self.pub_evt = self.create_publisher(String, '/pr0/pulverisations', 50)
        self.create_subscription(String, '/pr0/outil/commande', self.sur_commande, 10)
        self.create_subscription(JointState, '/pr0/joint_states', self.sur_joints, 20)
        self.create_subscription(Odometry, '/pr0/odom_verite', self.sur_verite, 10)
        self.create_subscription(Bool, '/pr0/arret_urgence', self.sur_au, QOS_ETAT)
        self.au = False
        self.cli_creer = self.create_client(SpawnEntity, f'/world/{self.monde}/create')
        self.cli_suppr = self.create_client(DeleteEntity, f'/world/{self.monde}/remove')
        self.pos = [0.0, 0.0]
        self.vit = [0.0, 0.0]
        self.cible = [0.0, 0.0]
        self.cuve = G.CUVE_ML
        self.action = None          # (seq, nom, données, t_debut)
        self.termine = -1
        self.resultat = 'ok'
        self.verite = None
        self.nb_traces = 0
        self.create_timer(0.02, self.boucle)

    # ------------------------------------------------------------------ entrées
    def sur_joints(self, m):
        for n, p, v in zip(m.name, m.position, m.velocity or [0.0] * len(m.name)):
            if n == 'joint_gantry_x':
                self.pos[0], self.vit[0] = p, v
            elif n == 'joint_carriage_y':
                self.pos[1], self.vit[1] = p, v

    def sur_verite(self, m):
        self.verite = (m.pose.pose.position.x, m.pose.pose.position.y, lacet(m.pose.pose.orientation))

    def sur_au(self, m):
        au = bool(m.data)
        if au and not self.au:
            self.cible = [self.pos[0], self.pos[1]]          # portique figé où il est
            if self.action is not None:
                seq, nom, d, t0 = self.action
                if nom == 'pulveriser':                       # coupure de la pompe : dose partielle
                    fraction = borne((self.temps() - t0 - G.LATENCE_POMPE_S) / max(1e-3, d['duree'] - G.LATENCE_POMPE_S), 0, 1)
                    self.cuve -= fraction * float(d.get('ml', G.DOSE_ML))
                    self.jet(False, d)
                self.action = None
                self.termine, self.resultat = seq, 'arret_urgence'
        self.au = au

    def sur_commande(self, m):
        d = charger_json(m)
        if not d or 'action' not in d:
            return
        if self.au:
            self.termine, self.resultat = d.get('seq', -1), 'arret_urgence'
            return
        if d['action'] == 'remplir':
            self.cuve = G.CUVE_ML
            self.get_logger().info('cuve remplie')
            self.termine, self.resultat = d.get('seq', -1), 'ok'
            return
        if self.action is not None:
            self.get_logger().warn(f"commande {d.get('seq')} refusée : action {self.action[0]} en cours")
            return
        maintenant = self.temps()
        if d['action'] == 'viser':
            x = borne(float(d['x']), -G.COURSE_X, G.COURSE_X)
            y = borne(float(d['y']), -G.COURSE_Y, G.COURSE_Y)
            if (x, y) != (float(d['x']), float(d['y'])):
                self.get_logger().warn(f"cible hors course ({d['x']:.3f}, {d['y']:.3f}) -> bornée")
            self.cible = [x, y]
        elif d['action'] == 'repos':
            self.cible = [0.0, 0.0]
        elif d['action'] == 'pulveriser':
            ml = float(d.get('ml', G.DOSE_ML))
            if self.cuve < ml:
                self.get_logger().error('cuve vide : pulvérisation impossible')
                self.termine, self.resultat = d['seq'], 'cuve_vide'
                return
            d['duree'] = G.LATENCE_POMPE_S + ml / G.DEBIT_POMPE_ML_S
            self.jet(True, d)
        self.action = (d['seq'], d['action'], d, maintenant)

    # ------------------------------------------------------------------ boucle 50 Hz
    def boucle(self):
        self.pub_x.publish(Float64(data=self.cible[0]))
        self.pub_y.publish(Float64(data=self.cible[1]))
        if self.action is not None:
            seq, nom, d, t0 = self.action
            dt = self.temps() - t0
            fini, res = False, 'ok'
            if nom in ('viser', 'repos'):
                ok = all(abs(self.pos[k] - self.cible[k]) < TOLERANCE for k in range(2)) and max(map(abs, self.vit)) < 0.01
                if ok:
                    fini = True
                elif dt > 4.0:
                    fini, res = True, 'delai_depasse'
            elif nom == 'pulveriser' and dt >= d['duree']:
                self.cuve -= float(d.get('ml', G.DOSE_ML))
                self.jet(False, d)
                fini = True
            if fini:
                self.action = None
                self.termine, self.resultat = seq, res
        th_a = (self.pos[0] + self.pos[1]) / R_POULIE_GT2
        th_b = (self.pos[0] - self.pos[1]) / R_POULIE_GT2
        self.pub_etat.publish(String(data=json.dumps(dict(
            termine=self.termine, resultat=self.resultat, occupe=self.action is not None,
            x=round(self.pos[0], 4), y=round(self.pos[1], 4), cible_x=self.cible[0], cible_y=self.cible[1],
            nema_a_deg=round(math.degrees(th_a), 1), nema_b_deg=round(math.degrees(th_b), 1),
            pompe=self.action is not None and self.action[1] == 'pulveriser', cuve_ml=round(self.cuve, 1),
            arret_urgence=self.au))))

    # ------------------------------------------------------------------ pompe et visuels
    def jet(self, marche, d):
        if marche:
            self.pub_evt.publish(String(data=json.dumps(dict(
                id=d.get('id'), ml=d.get('ml', G.DOSE_ML), t=self.temps(), x_portique=self.pos[0], y_portique=self.pos[1]))))
        if not self.visuels or self.verite is None:
            return
        rx, ry, rpsi = self.verite
        bx, by = vers_repere_monde(self.pos[0], self.pos[1], rx, ry, rpsi)
        if marche:
            self.creer('pr0_jet_actif', 'pr0_jet', bx, by, self.c['z_buse'])
        else:
            self.supprimer('pr0_jet_actif')
            self.nb_traces += 1
            self.creer(f'trace_{self.nb_traces:03d}', 'pr0_trace', bx, by, self.c['z_buse'] - G.DISTANCE_JET + 0.004)

    def creer(self, nom, modele, x, y, z):
        if not self.cli_creer.service_is_ready():
            return
        r = SpawnEntity.Request()
        r.entity_factory.name = nom
        r.entity_factory.allow_renaming = False
        r.entity_factory.sdf_filename = f'model://{modele}'
        r.entity_factory.pose.position.x, r.entity_factory.pose.position.y, r.entity_factory.pose.position.z = x, y, z
        self.cli_creer.call_async(r)

    def supprimer(self, nom):
        if not self.cli_suppr.service_is_ready():
            return
        r = DeleteEntity.Request()
        r.entity.name = nom
        r.entity.type = Entity.MODEL
        self.cli_suppr.call_async(r)

    def temps(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    rclpy.init()
    n = Outil()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
