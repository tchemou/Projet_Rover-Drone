"""Localisation du PR0 : GNSS RTK simulé (position au centimètre) + cap.

Gazebo fournit la pose exacte du robot (/pr0/odom_verite) ; ce nœud la dégrade comme un récepteur RTK fixé
(bruit gaussien de quelques millimètres en position et ~0,3° en cap) et la publie sur /pr0/pose, seule pose
utilisée par la navigation, la vision et le ciblage. La pose exacte n'est utilisée que par le nœud bilan.

Scénarios de dégradation (/pr0/rtk/mode, texte verrouillé, depuis la console) :
  fixe     : RTK fixé, σ = 4 mm (nominal) ;
  flottant : solution flottante, σ ~ 60 mm et biais lent plus fort (insuffisant pour viser une rosette) ;
  perte    : plus de correction ni de position publiée (masque, coupure radio).
État publié sur /pr0/rtk/etat (JSON, 2 Hz) : mode, σ en mm, âge de la dernière position.
"""
import json
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from .commun import QOS_ETAT, lacet, quaternion_lacet

MODES = {'fixe': 1.0, 'flottant': 15.0, 'perte': None}     # facteur sur σ


class Localisation(Node):
    def __init__(self):
        super().__init__('localisation')
        self.sigma_xy = self.declare_parameter('sigma_xy', 0.004).value
        self.sigma_cap = math.radians(self.declare_parameter('sigma_cap_deg', 0.3).value)
        self.periode = 1.0 / self.declare_parameter('frequence', 20.0).value
        self.alea = random.Random(7)
        self.pub = self.create_publisher(Odometry, '/pr0/pose', 10)
        self.tf = TransformBroadcaster(self)
        self.dernier = None
        self.biais = [0.0, 0.0]
        self.create_subscription(Odometry, '/pr0/odom_verite', self.sur_odom, 20)
        self.mode = 'fixe'
        self.t_pub = None
        self.pub_etat = self.create_publisher(String, '/pr0/rtk/etat', QOS_ETAT)
        self.create_subscription(String, '/pr0/rtk/mode', self.sur_mode, QOS_ETAT)
        self.create_timer(0.5, self.publier_etat)

    def sur_mode(self, m):
        mode = m.data.strip().lower()
        if mode in MODES and mode != self.mode:
            self.get_logger().warn(f'RTK : {self.mode} -> {mode}')
            self.mode = mode

    def publier_etat(self):
        k = MODES[self.mode]
        age = None
        if self.t_pub is not None:
            age = round(self.get_clock().now().nanoseconds * 1e-9 - self.t_pub, 2)
        self.pub_etat.publish(String(data=json.dumps(dict(
            mode=self.mode, sigma_mm=round(self.sigma_xy * 1000 * k, 1) if k else None, age_s=age))))

    def sur_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.dernier is not None and t - self.dernier < self.periode - 1e-4:
            return
        self.dernier = t
        k = MODES[self.mode]
        if k is None:
            return
        # biais lent (multitrajet) + bruit blanc : erreur typique d'un RTK fixé
        for i in range(2):
            self.biais[i] = 0.98 * self.biais[i] + self.alea.gauss(0, self.sigma_xy * 0.2 * k)
        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = 'parcelle'
        o.child_frame_id = 'base_link'
        p = m.pose.pose.position
        o.pose.pose.position.x = p.x + self.biais[0] + self.alea.gauss(0, self.sigma_xy * k)
        o.pose.pose.position.y = p.y + self.biais[1] + self.alea.gauss(0, self.sigma_xy * k)
        o.pose.pose.position.z = p.z
        psi = lacet(m.pose.pose.orientation) + self.alea.gauss(0, self.sigma_cap * min(k, 5.0))
        q = quaternion_lacet(psi)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist = m.twist
        self.pub.publish(o)
        self.t_pub = self.get_clock().now().nanoseconds * 1e-9
        tr = TransformStamped()
        tr.header = o.header
        tr.child_frame_id = 'base_link'
        tr.transform.translation.x, tr.transform.translation.y = o.pose.pose.position.x, o.pose.pose.position.y
        tr.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(tr)


def main():
    rclpy.init()
    n = Localisation()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
