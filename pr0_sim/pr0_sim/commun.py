"""Petits outils partagés par les nœuds du PR0."""
import json
import math

from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

# QoS « dernier état connu » : un nœud qui démarre plus tard reçoit quand même le dernier message
QOS_ETAT = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST)


def lacet(q):
    """Lacet (rad) d'un quaternion geometry_msgs."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_lacet(psi):
    return 0.0, 0.0, math.sin(psi / 2), math.cos(psi / 2)


def angle_norm(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def borne(v, lo, hi):
    return max(lo, min(hi, v))


def vers_repere_robot(x, y, rx, ry, rpsi):
    """Coordonnées d'un point du sol (x, y) dans le repère du robot (rx, ry, rpsi)."""
    dx, dy = x - rx, y - ry
    c, s = math.cos(rpsi), math.sin(rpsi)
    return c * dx + s * dy, -s * dx + c * dy


def vers_repere_monde(xr, yr, rx, ry, rpsi):
    c, s = math.cos(rpsi), math.sin(rpsi)
    return rx + c * xr - s * yr, ry + s * xr + c * yr


def charger_json(msg):
    try:
        return json.loads(msg.data)
    except (ValueError, AttributeError):
        return None


class PlanSemis:
    """Plan de semis (positions théoriques des rosettes) : connu du robot, comme sur une parcelle semée au GNSS RTK.

    Il ne dit rien de l'état sanitaire des plants.
    """

    def __init__(self, nb_rangs, nb_plants, inter_rang, pas, y_premier_rang, x_premier_plant):
        self.nb_rangs, self.nb_plants = int(nb_rangs), int(nb_plants)
        self.inter_rang, self.pas = float(inter_rang), float(pas)
        self.y0, self.x0 = float(y_premier_rang), float(x_premier_plant)

    @classmethod
    def depuis_parametres(cls, noeud):
        g = lambda n, d: noeud.declare_parameter(n, d).value
        return cls(g('semis.nb_rangs', 9), g('semis.nb_plants_rang', 37), g('semis.inter_rang', 0.15),
                   g('semis.pas', 0.2 / 3), g('semis.y_premier_rang', -0.15), g('semis.x_premier_plant', 0.0))

    def rang_y(self, r):
        return self.y0 + r * self.inter_rang

    def plant_x(self, i):
        return self.x0 + i * self.pas

    def positions(self):
        for r in range(self.nb_rangs):
            for i in range(self.nb_plants):
                yield f'r{r}_p{i:02d}', self.plant_x(i), self.rang_y(r)

    @property
    def x_fin(self):
        return self.plant_x(self.nb_plants - 1)

    def passes(self):
        """Centres Y des passes : le robot enjambe 3 rangs (voie 450 mm = 3 inter-rangs)."""
        return [self.rang_y(3 * k + 1) for k in range(self.nb_rangs // 3)]
