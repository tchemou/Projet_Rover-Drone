"""Pilote du train roulant du PR0 : Ackermann + mode pivot (Point 4 de l'Étape 0).

Entrée : /pr0/cmd_vel (geometry_msgs/Twist), exprimé au centre de l'essieu moteur arrière :
  - linear.x = vitesse d'avance (m/s), angular.z = vitesse de lacet (rad/s) -> mode Ackermann
    (2 roues AV braquées par servos DS3218, différentiel électronique sur les 2 JGY-370 AR) ;
  - linear.x = 0 et angular.z != 0 -> mode pivot sur place : roues AV à -57,3° / +57,3°, roues AR en
    contre-rotation, rotation pure autour du centre de l'essieu moteur (zéro ripage).
Sorties : consignes des articulations Gazebo (/pr0/cmd/joint_*), état sur /pr0/pilote/etat.
Sécurités : roues AR à l'arrêt tant que la direction n'a pas rejoint sa consigne au changement de mode,
arrêt si plus de consigne depuis 0,5 s, saturation des braquages (±60°) et des vitesses (40 tr/min),
arrêt d'urgence (/pr0/arret_urgence, std_msgs/Bool verrouillé) : moteurs coupés tant qu'il n'est pas réarmé ;
obstacle LiDAR (/pr0/obstacles, nœud obstacles) : un mouvement dont la zone est occupée est refusé (avance, recul ou
pivot), quelle que soit son origine (mission ou téléopération) ; sans nouvelles du LiDAR depuis 0,5 s, rien ne bouge.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from . import geometrie as G
from .commun import QOS_ETAT, borne, charger_json


class Pilote(Node):
    def __init__(self):
        super().__init__('pilote')
        self.pubs = {j: self.create_publisher(Float64, f'/pr0/cmd/{j}', 10)
                     for j in ('joint_wheel_left', 'joint_wheel_right', 'joint_steer_left', 'joint_steer_right')}
        self.pub_etat = self.create_publisher(String, '/pr0/pilote/etat', 10)
        self.create_subscription(Twist, '/pr0/cmd_vel', self.sur_cmd, 10)
        self.create_subscription(JointState, '/pr0/joint_states', self.sur_joints, 20)
        self.create_subscription(Bool, '/pr0/arret_urgence', self.sur_au, QOS_ETAT)
        self.create_subscription(String, '/pr0/obstacles', self.sur_obstacles, 10)
        self.obst, self.t_obst = {}, None
        self.au = False
        self.cmd = (0.0, 0.0)
        self.t_cmd = None
        self.braq = {'joint_steer_left': 0.0, 'joint_steer_right': 0.0}
        self.mode = 'arret'
        self.consigne_braq = (0.0, 0.0)
        self.create_timer(0.02, self.boucle)

    def sur_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.t_cmd = self.get_clock().now()

    def sur_obstacles(self, m):
        self.obst = charger_json(m) or {}
        self.t_obst = time.monotonic()

    def bloque(self, v, w):
        """Zone LiDAR du mouvement demandé occupée (ou LiDAR silencieux) : on refuse le mouvement."""
        if self.t_obst is None or time.monotonic() - self.t_obst > 0.5:
            return 'lidar'
        if v > 1e-4 and self.obst.get('avant'):
            return 'avant'
        if v < -1e-4 and self.obst.get('arriere'):
            return 'arriere'
        if abs(v) <= 1e-4 and abs(w) > 1e-4 and self.obst.get('pivot'):
            return 'pivot'
        return None

    def sur_au(self, m):
        if m.data != self.au:
            self.get_logger().warn('ARRÊT D\'URGENCE' if m.data else 'arrêt d\'urgence réarmé')
        self.au = bool(m.data)

    def sur_joints(self, m):
        for n, p in zip(m.name, m.position):
            if n in self.braq:
                self.braq[n] = p

    def boucle(self):
        v, w = self.cmd
        if self.t_cmd is None or (self.get_clock().now() - self.t_cmd).nanoseconds > 0.5e9:
            v, w = 0.0, 0.0
        if self.au:
            v, w = 0.0, 0.0
        obstacle = self.bloque(v, w) if (abs(v) > 1e-4 or abs(w) > 1e-4) else None
        if obstacle:
            v, w = 0.0, 0.0
        if abs(v) < 1e-4 and abs(w) > 1e-4:
            mode = 'pivot'
            d_g, d_d = -G.ANGLE_PIVOT, G.ANGLE_PIVOT
            v_g, v_d = -w * G.VOIE / 2, w * G.VOIE / 2
        else:
            mode = 'ackermann' if abs(v) > 1e-4 else 'arret'
            # braquage borné à ±60° : on réduit la vitesse de lacet si besoin
            if abs(v) > 1e-4 and abs(w) > 1e-6:
                r_min = G.EMPATTEMENT / math.tan(G.BRAQUAGE_MAX) + G.VOIE / 2
                if abs(v / w) < r_min:
                    w = math.copysign(abs(v) / r_min, w)
            d_g, d_d, v_g, v_d = G.braquages_ackermann(v, w)
            if mode == 'arret':           # à l'arrêt, la direction garde sa dernière consigne
                d_g, d_d = self.consigne_braq
        # direction pas encore en place (changement de mode) : on attend avant de rouler
        ecart = max(abs(d_g - self.braq['joint_steer_left']), abs(d_d - self.braq['joint_steer_right']))
        pret = ecart < math.radians(4.0)
        if not pret:
            v_g = v_d = 0.0
        w_g, w_d = v_g / G.R_ROUE, v_d / G.R_ROUE
        k = max(1.0, abs(w_g) / G.OMEGA_ROUE_MAX, abs(w_d) / G.OMEGA_ROUE_MAX)
        d_g, d_d = borne(d_g, -G.BRAQUAGE_MAX, G.BRAQUAGE_MAX), borne(d_d, -G.BRAQUAGE_MAX, G.BRAQUAGE_MAX)
        self.consigne_braq = (d_g, d_d)
        self.envoyer('joint_steer_left', d_g)
        self.envoyer('joint_steer_right', d_d)
        self.envoyer('joint_wheel_left', w_g / k)
        self.envoyer('joint_wheel_right', w_d / k)
        self.mode = mode
        self.pub_etat.publish(String(data=json.dumps(dict(
            mode='arret_urgence' if self.au else mode, direction_prete=pret, obstacle=obstacle, braquage_g_deg=round(math.degrees(self.braq['joint_steer_left']), 1),
            braquage_d_deg=round(math.degrees(self.braq['joint_steer_right']), 1),
            roue_g_rad_s=round(w_g / k, 3), roue_d_rad_s=round(w_d / k, 3)))))

    def envoyer(self, j, val):
        self.pubs[j].publish(Float64(data=float(val)))


def main():
    rclpy.init()
    n = Pilote()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
