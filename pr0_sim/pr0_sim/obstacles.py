"""Sécurité LiDAR du PR0 : arrêt devant les obstacles.

Capteur : RPLIDAR A1 simulé (/pr0/lidar/scan, 360°, 1°, 10 Hz, 0,15 à 12 m), posé à l'avant du cadre haut ; son plan
de balayage passe au-dessus du robot et des plants (430 mm au cran T3, 370 mm au cran T1) : les rangs ne le gênent pas.

Zones de protection (repère robot, +X avant) :
  avant    rectangle devant le pare-chocs (X = +0,24 m), largeur du robot + 5 cm de chaque côté, longueur
           0,30 m + 0,6 s x vitesse demandée (0,40 m à 0,16 m/s) ;
  arrière  le même derrière le robot (marche arrière) ;
  pivot    disque de 0,62 m autour du centre de l'essieu moteur (balayage du robot en rotation sur place + 13 cm).
Un obstacle dans la zone du mouvement demandé le bloque ; la voie est déclarée libre après 1 s sans point dans la zone
agrandie de 10 cm (hystérésis). Capteur muet plus de 0,5 s : tout mouvement est bloqué (sécurité positive).
Les infrastructures connues de la carte (borne de la station de recharge) sont exclues, sinon le robot ne pourrait
pas s'y garer.

Sorties : /pr0/obstacles (JSON à 10 Hz) lu par le pilote (qui bloque les roues) et par la mission (qui attend).
Essais : /pr0/obstacles/essai (JSON {"action": "placer", "type": "personne"|"caisse"} ou {"action": "retirer"}) place
un obstacle de test dans Gazebo 1 m devant le robot.
"""
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from . import geometrie as G
from .commun import charger_json, lacet, vers_repere_monde

LIDAR_X = 0.170                 # position du LiDAR dans le repère robot
X_AVANT, X_ARRIERE = 0.24, -0.25
DEMI_LARGEUR = 0.25 + 0.05
L_MIN, T_ANTICIPATION = 0.30, 0.6
R_PIVOT = 0.62
HYSTERESIS, DELAI_LIBRE, DELAI_MUET = 0.10, 1.0, 0.5
PORTEE_AFFICHAGE = 2.5
# borne + toit de la station (monde), marge comprise
EXCLUSIONS = [(-1.32, -1.02, -0.21, 0.21)]

SDF_ESSAI = {
    'personne': ('Personne (1,75 m)', '<link name="l"><collision name="c"><pose>0 0 0.85 0 0 0</pose><geometry><cylinder>'
                 '<radius>0.18</radius><length>1.7</length></cylinder></geometry></collision>{v}</link>',
                 [('<pose>0 0 0.45 0 0 0</pose><geometry><box><size>0.22 0.34 0.9</size></box></geometry>', '0.15 0.2 0.35'),
                  ('<pose>0 0 1.2 0 0 0</pose><geometry><box><size>0.26 0.42 0.62</size></box></geometry>', '0.95 0.55 0.08'),
                  ('<pose>0 0 1.62 0 0 0</pose><geometry><sphere><radius>0.11</radius></sphere></geometry>', '0.8 0.62 0.5')]),
    'caisse': ('Caisse (60 cm)', '<link name="l"><collision name="c"><pose>0 0 0.3 0 0 0</pose><geometry><box>'
               '<size>0.4 0.5 0.6</size></box></geometry></collision>{v}</link>',
               [('<pose>0 0 0.3 0 0 0</pose><geometry><box><size>0.4 0.5 0.6</size></box></geometry>', '0.55 0.38 0.2')]),
}


class Obstacles(Node):
    def __init__(self):
        super().__init__('obstacles')
        self.monde = self.declare_parameter('monde', 'parcelle_pr0').value
        self.pub = self.create_publisher(String, '/pr0/obstacles', 10)
        self.create_subscription(LaserScan, '/pr0/lidar/scan', self.sur_scan, 5)
        self.create_subscription(Odometry, '/pr0/pose', self.sur_pose, 20)
        self.create_subscription(Odometry, '/pr0/odom_verite', self.sur_verite, 10)
        self.create_subscription(Twist, '/pr0/cmd_vel', self.sur_cmd, 10)
        self.create_subscription(String, '/pr0/obstacles/essai', self.sur_essai, 10)
        self.cli_creer = self.create_client(SpawnEntity, f'/world/{self.monde}/create')
        self.cli_suppr = self.create_client(DeleteEntity, f'/world/{self.monde}/remove')
        self.pose = self.verite = None
        self.v_cmd = 0.0
        self.t_scan = None
        self.zones = {z: dict(bloque=False, d=None, t_libre=None) for z in ('avant', 'arriere', 'pivot')}
        self.points = []
        self.essais = []
        self.create_timer(0.1, self.publier, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def sur_pose(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, lacet(m.pose.pose.orientation))

    def sur_verite(self, m):
        self.verite = (m.pose.pose.position.x, m.pose.pose.position.y, lacet(m.pose.pose.orientation))

    def sur_cmd(self, m):
        self.v_cmd = m.linear.x

    def exclu(self, xr, yr):
        if self.pose is None:
            return False
        x, y = vers_repere_monde(xr, yr, *self.pose)
        return any(a <= x <= b and c <= y <= d for a, b, c, d in EXCLUSIONS)

    def sur_scan(self, m):
        maintenant = time.monotonic()
        self.t_scan = maintenant
        l_av = L_MIN + T_ANTICIPATION * max(0.0, self.v_cmd)
        l_ar = L_MIN + T_ANTICIPATION * max(0.0, -self.v_cmd)
        dist = {z: None for z in self.zones}
        proche = {z: None for z in self.zones}        # distance du plus proche point de la zone agrandie (hystérésis)
        pts = []
        a = m.angle_min
        for r in m.ranges:
            if m.range_min <= r <= m.range_max and math.isfinite(r):
                xr, yr = LIDAR_X + r * math.cos(a), r * math.sin(a)
                if not self.exclu(xr, yr):
                    if r <= PORTEE_AFFICHAGE:
                        pts.append((xr, yr))
                    lat = abs(yr) <= DEMI_LARGEUR + HYSTERESIS
                    if lat and X_AVANT <= xr <= X_AVANT + l_av + HYSTERESIS:
                        d = xr - X_AVANT
                        if abs(yr) <= DEMI_LARGEUR and d <= l_av:
                            dist['avant'] = d if dist['avant'] is None else min(dist['avant'], d)
                        proche['avant'] = d if proche['avant'] is None else min(proche['avant'], d)
                    if lat and X_ARRIERE - l_ar - HYSTERESIS <= xr <= X_ARRIERE:
                        d = X_ARRIERE - xr
                        if abs(yr) <= DEMI_LARGEUR and d <= l_ar:
                            dist['arriere'] = d if dist['arriere'] is None else min(dist['arriere'], d)
                        proche['arriere'] = d if proche['arriere'] is None else min(proche['arriere'], d)
                    rp = math.hypot(xr - G.X_ESSIEU_AR, yr)
                    if rp <= R_PIVOT + HYSTERESIS:
                        if rp <= R_PIVOT:
                            dist['pivot'] = rp if dist['pivot'] is None else min(dist['pivot'], rp)
                        proche['pivot'] = rp if proche['pivot'] is None else min(proche['pivot'], rp)
            a += m.angle_increment
        for z, e in self.zones.items():
            if dist[z] is not None:
                e['bloque'], e['t_libre'] = True, None
            elif e['bloque']:
                if proche[z] is not None:
                    e['t_libre'] = None
                elif e['t_libre'] is None:
                    e['t_libre'] = maintenant
                elif maintenant - e['t_libre'] >= DELAI_LIBRE:
                    e['bloque'], e['t_libre'] = False, None
            e['d'] = None if not e['bloque'] else dist[z] if dist[z] is not None else proche[z]
        self.points = pts
        self.publier()

    def publier(self):
        muet = self.t_scan is None or time.monotonic() - self.t_scan > DELAI_MUET
        d = dict(muet=muet, avant=self.zones['avant']['bloque'] or muet, arriere=self.zones['arriere']['bloque'] or muet,
                 pivot=self.zones['pivot']['bloque'] or muet,
                 d_avant=self.zones['avant']['d'], d_arriere=self.zones['arriere']['d'], d_pivot=self.zones['pivot']['d'],
                 essais=[[e['type'], e['x'], e['y'], e['psi']] for e in self.essais])
        if self.pose is not None and not muet:
            d['points'] = [[round(v, 3) for v in vers_repere_monde(x, y, *self.pose)] for x, y in self.points[::2]]
        self.pub.publish(String(data=json.dumps(d)))

    # ---------------------------------------------------------------- obstacles d'essai dans Gazebo
    def sur_essai(self, m):
        d = charger_json(m) or {}
        if d.get('action') == 'placer' and d.get('type') in SDF_ESSAI and self.verite and self.cli_creer.service_is_ready():
            x, y, psi = self.verite
            nom = f"essai_{d['type']}_{len(self.essais) + 1}_{int(time.time()) % 10000}"
            libelle, corps, visuels = SDF_ESSAI[d['type']]
            v = ''.join(f'<visual name="v{i}">{g}<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>'
                        for i, (g, c) in enumerate(visuels))
            r = SpawnEntity.Request()
            r.entity_factory.name = nom
            r.entity_factory.allow_renaming = False
            r.entity_factory.sdf = f'<sdf version="1.9"><model name="{nom}"><static>true</static>{corps.format(v=v)}</model></sdf>'
            r.entity_factory.pose.position.x = x + 1.0 * math.cos(psi)
            r.entity_factory.pose.position.y = y + 1.0 * math.sin(psi)
            r.entity_factory.pose.orientation.z, r.entity_factory.pose.orientation.w = math.sin(psi / 2), math.cos(psi / 2)
            self.cli_creer.call_async(r)
            self.essais.append(dict(nom=nom, type=d['type'], x=round(x + math.cos(psi), 3), y=round(y + math.sin(psi), 3),
                                    psi=round(psi, 3)))
            self.get_logger().info(f'{libelle} placée 1 m devant le robot')
        elif d.get('action') == 'retirer' and self.cli_suppr.service_is_ready():
            for e in self.essais:
                r = DeleteEntity.Request()
                r.entity.name = e['nom']
                r.entity.type = Entity.MODEL
                self.cli_suppr.call_async(r)
            self.essais = []


def main():
    rclpy.init()
    n = Obstacles()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
