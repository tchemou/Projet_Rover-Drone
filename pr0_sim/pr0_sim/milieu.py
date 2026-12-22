"""Capteurs du milieu du PR0 et indicateur de risque de cercosporiose (cahier des charges : EF-08, EF-09, EF-21).

Capteurs simulés (liste du cahier des charges, § 6.5) :
  - air : température et humidité relative (DHT22 ou SHT31 ; seul le SHT31 tient 1 mesure par seconde,
    le DHT22 est limité à 1 mesure toutes les 2 s) ; précision modélisée ±0,2 °C, ±2 % HR ;
  - sol : humidité volumique (sonde capacitive, ±3 %) et température (DS18B20, ±0,5 °C, pas de 0,0625 °C),
    lues au point où se trouve le rover (l'enfoncement de la sonde n'est pas modélisé).
Le climat suit un scénario de journée (cycle jour / nuit) choisi dans la console : « sec », « chaud » ou
« humide ». L'heure locale avance avec le temps simulé à partir de heure_depart. À la station, le rover
enregistre le climat en continu : les 24 h qui précèdent le lancement sont donc reconstituées à partir du scénario.

Indicateur de risque (EF-09, conditions d'infection du Bulletin de santé du végétal reprises au cahier des charges),
recalculé à chaque mesure sur les 24 dernières heures :
  élevé  : humidité >= 90 % pendant au moins 5 h consécutives avec une température de 27 à 32 °C sur cette période ;
  modéré : une seule des deux conditions est remplie (humidité >= 90 % pendant 5 h, ou 27-32 °C pendant 5 h) ;
  faible : aucune.

Sorties : /pr0/milieu (JSON, 2 fois par seconde en temps réel, horloge du PC : exigence « au moins 1 fois/s »),
/pr0/milieu/historique (JSON verrouillé, 24 h au pas de 6 min, republié chaque minute).
Entrée : /pr0/milieu/scenario (texte verrouillé : sec | chaud | humide).
"""
import json
import math
import random

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .commun import QOS_ETAT

# Journées types : température moyenne et amplitude (maximum à 15 h), humidité moyenne et amplitude (minimum à 15 h),
# humidité du sol de base (% volumique)
SCENARIOS = {
    'sec': dict(nom='Temps sec', t_moy=19.5, t_amp=6.0, hr_moy=62.0, hr_amp=18.0, sol=14.0),
    'chaud': dict(nom='Chaud et sec', t_moy=26.0, t_amp=6.0, hr_moy=60.0, hr_amp=20.0, sol=19.0),
    'humide': dict(nom='Chaud et humide', t_moy=27.5, t_amp=3.5, hr_moy=95.0, hr_amp=4.0, sol=33.0),
}
PAS_H = 0.1             # historique : un point toutes les 6 min
SEUIL_HR = 90.0
T_MIN, T_MAX = 27.0, 32.0
DUREE_H = 5.0


def climat(sc, h):
    """Température (°C) et humidité relative (%) de la journée type à l'heure h (h peut sortir de 0-24)."""
    c = math.cos(2 * math.pi * (h - 15.0) / 24.0)
    return sc['t_moy'] + sc['t_amp'] * c, min(100.0, max(15.0, sc['hr_moy'] - sc['hr_amp'] * c))


def plus_longue_serie(points, cond):
    """Durée (h) de la plus longue suite de points consécutifs vérifiant cond ; points = [(h, T, HR)] triés."""
    meilleure, debut, prec = 0.0, None, None
    for i, p in enumerate(points):
        pas = (points[i + 1][0] - p[0]) if i + 1 < len(points) else PAS_H
        pas = min(pas, 0.25)
        if cond(p):
            if debut is None or (prec is not None and p[0] - prec > 0.25):
                debut = p[0]
            meilleure = max(meilleure, p[0] + pas - debut)
            prec = p[0]
        else:
            debut, prec = None, None
    return min(meilleure, 24.0)


def risque(points):
    hr = plus_longue_serie(points, lambda p: p[2] >= SEUIL_HR)
    tt = plus_longue_serie(points, lambda p: T_MIN <= p[1] <= T_MAX)
    joint = plus_longue_serie(points, lambda p: p[2] >= SEUIL_HR and T_MIN <= p[1] <= T_MAX)
    if joint >= DUREE_H:
        niveau = 'eleve'
    elif hr >= DUREE_H or tt >= DUREE_H:
        niveau = 'modere'
    else:
        niveau = 'faible'
    return dict(niveau=niveau, hr90_h=round(hr, 1), t27_32_h=round(tt, 1), joint_h=round(joint, 1))


class Milieu(Node):
    def __init__(self):
        super().__init__('milieu')
        self.heure_depart = float(self.declare_parameter('heure_depart', 10.0).value)
        self.scenario = self.declare_parameter('scenario', 'chaud').value
        if self.scenario not in SCENARIOS:
            self.scenario = 'chaud'
        self.alea = random.Random(7)
        self.pose = (-0.55, 0.0)
        self.derive_t = self.derive_hr = 0.0
        self.mesures = []            # [h, T, HR] des mesures en direct (moyennes par minute)
        self.minute = []
        self.n = 0
        self.pub = self.create_publisher(String, '/pr0/milieu', 10)
        self.pub_histo = self.create_publisher(String, '/pr0/milieu/historique', QOS_ETAT)
        self.create_subscription(Odometry, '/pr0/pose', self.sur_pose, 10)
        self.create_subscription(String, '/pr0/milieu/scenario', self.sur_scenario, QOS_ETAT)
        mur = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.mesurer, clock=mur)
        self.create_timer(60.0, self.publier_historique, clock=mur)
        self.get_logger().info(f'capteurs du milieu : scénario « {SCENARIOS[self.scenario]["nom"]} », 2 mesures/s')

    def heure(self):
        return self.heure_depart + self.get_clock().now().nanoseconds * 1e-9 / 3600.0

    def sur_pose(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)

    def sur_scenario(self, m):
        s = m.data.strip()
        if s in SCENARIOS and s != self.scenario:
            self.scenario = s
            self.mesures.clear()
            self.minute.clear()
            self.get_logger().info(f'scénario météo : {SCENARIOS[s]["nom"]}')
            self.publier_historique()

    def points_24h(self, h):
        """Historique des 24 dernières heures : journée type avant les mesures en direct, puis les mesures."""
        sc = SCENARIOS[self.scenario]
        debut_direct = self.mesures[0][0] if self.mesures else h
        pts = []
        k = h - 24.0
        while k < debut_direct - 1e-9:
            t, hr = climat(sc, k)
            pts.append((round(k, 3), t, hr))
            k += PAS_H
        return pts + [tuple(p) for p in self.mesures if p[0] >= h - 24.0]

    def mesurer(self):
        sc = SCENARIOS[self.scenario]
        h = self.heure()
        t, hr = climat(sc, h)
        # variations lentes du microclimat (marche aléatoire bornée) + bruit des capteurs
        self.derive_t = max(-0.8, min(0.8, self.derive_t + self.alea.gauss(0, 0.03)))
        self.derive_hr = max(-3.0, min(3.0, self.derive_hr + self.alea.gauss(0, 0.1)))
        air_t = round(t + self.derive_t + self.alea.gauss(0, 0.1), 1)
        air_hr = round(min(100.0, max(0.0, hr + self.derive_hr + self.alea.gauss(0, 0.8))), 1)
        x, y = self.pose
        # humidité du sol : base du scénario + hétérogénéité de la parcelle (zone plus humide vers x = 1,6 m)
        sol_h = sc['sol'] + 2.5 * math.sin(2.1 * x + 0.7) * math.cos(3.3 * y) \
            + 4.0 * math.exp(-((x - 1.6) ** 2 + (y - 0.3) ** 2) / 0.15) + self.alea.gauss(0, 0.6)
        sol_t = sc['t_moy'] - 1.5 + 0.35 * sc['t_amp'] * math.cos(2 * math.pi * (h - 17.0) / 24.0) + self.alea.gauss(0, 0.05)
        sol_t = round(sol_t / 0.0625) * 0.0625
        self.minute.append((air_t, air_hr))
        if len(self.minute) >= 120:                     # une minute à 2 mesures/s -> un point d'historique
            self.mesures.append([round(h, 4), sum(a for a, _ in self.minute) / len(self.minute),
                                 sum(b for _, b in self.minute) / len(self.minute)])
            self.minute.clear()
        pts = self.points_24h(h)
        pts.append((h, air_t, air_hr))
        self.n += 1
        d = dict(n=self.n, t=round(self.get_clock().now().nanoseconds * 1e-9, 2), heure=round(h % 24, 4),
                 scenario=self.scenario, scenario_nom=sc['nom'], air_t=air_t, air_hr=air_hr,
                 sol_hum=round(max(0.0, sol_h), 1), sol_t=round(sol_t, 2), risque=risque(pts))
        self.pub.publish(String(data=json.dumps(d)))

    def publier_historique(self):
        h = self.heure()
        pts = self.points_24h(h)
        self.pub_histo.publish(String(data=json.dumps(dict(
            scenario=self.scenario, heure=round(h % 24, 4),
            points=[[round(p[0] - h, 3), round(p[1], 2), round(p[2], 1)] for p in pts]))))


def main():
    rclpy.init()
    n = Milieu()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
