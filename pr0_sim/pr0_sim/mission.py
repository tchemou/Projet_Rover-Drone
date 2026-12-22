"""Mission autonome du PR0 (rover seul) : parcours de la parcelle et traitement localisé des rosettes atteintes.

Déroulé, fidèle à l'Étape 0 :
  - le robot enjambe 3 rangs (voie 450 mm), ses roues restent dans 1 allée sur 3 (trafic contrôlé) ;
  - suivi de rang en mode Ackermann (|δ| <= 10°) par poursuite pure sur l'axe de la passe ;
  - arrêt strict tous les 3 plants (200 mm) : le portique CoreXY (340 x 180 mm) couvre alors la grille 3 x 3 ;
  - à chaque arrêt, chaque rosette classée « malade » ou « début » par la vision et à portée de buse reçoit
    une dose de 3 mL au centre de la rosette (pompe ON/OFF, buse à 70 mm du feuillage) ;
  - demi-tour en tournière en mode pivot (rotation sur place autour de l'essieu moteur, hors plantes),
    décalage de 450 mm, puis passe suivante en sens inverse.

Pilotage (console de commande) sur /pr0/mission/commande, texte JSON {"action": ...} :
  demarrer        lance (ou relance) le parcours ; les passes déjà faites et les plants déjà traités sont sautés
  pause/reprendre suspend / reprend la mission là où elle en était (le robot s'arrête net)
  retour_station  sort de la parcelle par l'avant, rejoint la tournière puis la station en enjambant les rangs
  traiter         {"id": "r4_p17"} : traitement manuel d'un plant à portée du portique (robot à l'arrêt)
  remplir         remplissage de la cuve (robot à la station)
Sécurités : arrêt d'urgence (/pr0/arret_urgence) et perte du RTK fixé (/pr0/rtk/etat) suspendent la mission ;
elle reprend seule après un retour du RTK, jamais après un arrêt d'urgence (« reprendre » obligatoire).
Perte de liaison (/pr0/liaison : signes de vie des consoles opérateur, 5 par seconde, relayés par le nœud console) :
dès qu'une console opérateur s'est manifestée, 0,5 s sans signe de vie (onglet fermé, réseau coupé, console arrêtée)
arrête le robot (vitesse nulle, mission en pause, téléopération coupée) ; reprise manuelle obligatoire.
Obstacle (/pr0/obstacles, LiDAR) : si la zone du prochain mouvement est occupée, la mission s'arrête (phase « obstacle »)
et repart seule 1 s après que la voie est libre ; le pilote bloque de toute façon les roues (double sécurité).
Sorties : /pr0/mission/etat (JSON, verrouillé), /pr0/mission/evenements (journal, JSON par événement).
"""
import json
import math
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from . import geometrie as G
from .commun import PlanSemis, QOS_ETAT, angle_norm, borne, charger_json, lacet, vers_repere_robot

V_RANG = 0.16              # m/s en suivi de rang (JGY-370 : 0,25 m/s max)
V_TOURNIERE = 0.15
W_PIVOT = 0.6              # rad/s en mode pivot
LOOKAHEAD = 0.30
X_SORTIE = 0.55            # distance entre le dernier plant et le centre du robot avant de pivoter (balayage)
STATION = (-0.55, 0.0, 0.0)
PHASES_LIBRES = ('attente', 'station', 'terminee', 'pause', 'arret_urgence')   # robot à l'arrêt, à l'opérateur


class Arret(Exception):
    pass


class RetourStation(Exception):
    pass


class Interrompu(Exception):
    pass


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        self.cran = self.declare_parameter('cran', 'T3').value
        self.demarrer = self.declare_parameter('demarrer', False).value
        self.dose = self.declare_parameter('dose_ml', G.DOSE_ML).value
        self.semis = PlanSemis.depuis_parametres(self)
        self.positions = {i: (x, y) for i, x, y in self.semis.positions()}
        self.pub_cmd = self.create_publisher(Twist, '/pr0/cmd_vel', 10)
        self.pub_outil = self.create_publisher(String, '/pr0/outil/commande', 10)
        self.pub_etat = self.create_publisher(String, '/pr0/mission/etat', QOS_ETAT)
        self.pub_evt = self.create_publisher(String, '/pr0/mission/evenements', 100)
        self.pose = None
        self.t_pose = None
        self.carte = {}
        self.outil = {}
        self.rtk = {}
        self.seq = 0
        self.traites = {}
        self.passes_faites = set()
        self.etat = dict(phase='attente', passe=0, arret=0, traites=0, debut_s=None, y_passe=None, cap_passe=None,
                         nb_passes=len(self.semis.passes()), nb_arrets=len(range(1, self.semis.nb_plants + 2, 3)))
        # demandes de l'opérateur (écrites par les rappels ROS, lues par le fil de mission)
        self.lancer = bool(self.demarrer)
        self.pause = False
        self.retour = False
        self.au = False
        self.file_manuelle = []
        self.en_manuel = False
        self.create_subscription(Odometry, '/pr0/pose', self.sur_pose, 20)
        self.create_subscription(String, '/pr0/carte', self.sur_carte, 5)
        self.create_subscription(String, '/pr0/outil/etat', lambda m: self.outil.update(charger_json(m) or {}), QOS_ETAT)
        self.create_subscription(String, '/pr0/rtk/etat', lambda m: self.rtk.update(charger_json(m) or {}), QOS_ETAT)
        self.create_subscription(Bool, '/pr0/arret_urgence', self.sur_au, QOS_ETAT)
        self.create_subscription(String, '/pr0/mission/commande', self.sur_commande, 10)
        self.t_vie = None            # dernier signe de vie d'une console opérateur (horloge du PC)
        self.v_roues = 0.0           # vitesse linéaire max des 2 roues motrices (encodeurs), m/s
        self.arret_attendu = None    # instant du dernier signe de vie, tant que l'arrêt complet n'est pas constaté
        self.create_subscription(JointState, '/pr0/joint_states', self.sur_roues, 20)
        self.liaison_perdue = False
        self.create_subscription(String, '/pr0/liaison', self.sur_liaison, 10)
        self.create_timer(0.02, self.surveiller_liaison, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.obst, self.t_obst = {}, None
        self.create_subscription(String, '/pr0/obstacles', self.sur_obstacles, 10)
        self.create_timer(0.25, self.publier_etat)

    # ------------------------------------------------------------------ entrées
    def sur_pose(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, lacet(m.pose.pose.orientation))
        self.t_pose = time.monotonic()

    def sur_carte(self, m):
        d = charger_json(m)
        if d is not None:
            self.carte = {p['id']: p for p in d}

    def sur_au(self, m):
        au = bool(m.data)
        if au and not self.au:
            if self.etat['phase'] not in ('attente', 'station', 'terminee'):
                self.pause = True              # la reprise après un arrêt d'urgence est toujours manuelle
            self.evenement('alerte', "Arrêt d'urgence : moteurs et pompe coupés")
        elif not au and self.au:
            self.evenement('info', "Arrêt d'urgence réarmé : « Reprendre » pour continuer")
        self.au = au

    def sur_liaison(self, m):
        d = charger_json(m)
        if isinstance(d, dict) and d.get('vie'):
            self.t_vie = time.monotonic()

    def sur_obstacles(self, m):
        self.obst = charger_json(m) or {}
        self.t_obst = time.monotonic()

    def zone_bloquee(self, v, w):
        if self.t_obst is None or time.monotonic() - self.t_obst > 0.5 or self.obst.get('muet'):
            return 'lidar'
        if v > 1e-4 and self.obst.get('avant'):
            return 'avant'
        if v < -1e-4 and self.obst.get('arriere'):
            return 'arriere'
        if abs(v) <= 1e-4 and abs(w) > 1e-4 and self.obst.get('pivot'):
            return 'pivot'
        return None

    def attendre_voie(self, v, w):
        """Obstacle dans la zone du mouvement demandé : arrêt, puis reprise automatique quand la voie est libre."""
        zone = self.zone_bloquee(v, w)
        if zone is None:
            return
        self.commande(0.0, 0.0)
        phase, t0 = self.etat['phase'], self.t()
        d = self.obst.get(f'd_{zone}')
        if zone == 'lidar':
            self.evenement('alerte', 'LiDAR muet : robot arrêté par sécurité')
        else:
            ou = {'avant': 'devant', 'arriere': 'derrière', 'pivot': 'dans la zone de rotation'}[zone]
            cote = f' à {d * 100:.0f} cm' if d is not None else ''
            self.evenement('alerte', f'Obstacle {ou}{cote} : robot arrêté, reprise automatique quand la voie sera libre',
                           obstacle=zone, distance_m=d)
        self.etat['phase'] = 'obstacle'
        while self.zone_bloquee(v, w):
            self.verifier()
            self.etat['phase'] = 'obstacle'
            self.commande(0.0, 0.0)
            time.sleep(0.05)
        self.etat['phase'] = phase
        self.evenement('info', f'Voie libre : reprise après {self.t() - t0:.0f} s d\'attente')

    def sur_roues(self, m):
        v = [abs(vel) * G.R_ROUE for n, vel in zip(m.name, m.velocity) if n in ('joint_wheel_left', 'joint_wheel_right')]
        if v:
            self.v_roues = max(v)

    def surveiller_liaison(self):
        """Chien de garde de la liaison opérateur (horloge du PC, indépendante du facteur temps réel)."""
        if self.t_vie is None:
            return                                     # aucune console opérateur encore connectée : rien à surveiller
        perdue = time.monotonic() - self.t_vie > 0.5
        if perdue and not self.liaison_perdue:
            self.liaison_perdue = True
            self.arret_attendu = self.t_vie
            self.commande(0.0, 0.0)                    # coupe aussi une téléopération en cours
            if self.etat['phase'] not in ('attente', 'station', 'terminee'):
                self.pause = True
            self.evenement('alerte', f'Liaison avec la console perdue : robot arrêté (il roulait à {self.v_roues * 1000:.0f} mm/s)')
        elif perdue:
            self.commande(0.0, 0.0)
        elif self.liaison_perdue:
            self.liaison_perdue = False
            self.evenement('info', 'Liaison rétablie : « Reprendre » pour continuer' if self.pause else 'Liaison rétablie')
        if self.arret_attendu is not None and self.v_roues < 0.005:
            d = time.monotonic() - self.arret_attendu
            self.evenement('info', f'Arrêt complet {d:.2f} s après le dernier signe de vie de la console'.replace('.', ','),
                           arret_liaison_s=round(d, 3))
            self.arret_attendu = None

    def sur_commande(self, m):
        d = charger_json(m) or {}
        a = d.get('action')
        ph = self.etat['phase']
        qui = d.get('par', 'console')
        if self.liaison_perdue and a in ('demarrer', 'reprendre', 'retour_station', 'traiter'):
            self.evenement('alerte', 'Commande refusée : liaison avec la console perdue')
            return
        if a == 'demarrer':
            if ph in ('attente', 'station', 'terminee'):
                self.lancer, self.pause, self.retour = True, False, False
                self.evenement('info', f'Mission lancée par {qui}')
        elif a == 'pause':
            if ph not in PHASES_LIBRES:
                self.pause = True
                self.evenement('info', f'Pause demandée par {qui}')
        elif a == 'reprendre':
            if self.au:
                self.evenement('alerte', "Reprise refusée : arrêt d'urgence actif")
            elif self.pause:
                self.pause = False
                self.evenement('info', f'Reprise demandée par {qui}')
        elif a == 'retour_station':
            if ph not in ('station', 'retour'):
                self.retour = True
                self.pause = self.au               # un arrêt d'urgence reste prioritaire
                self.evenement('info', f'Retour à la station demandé par {qui}')
        elif a == 'traiter' and d.get('id') in self.positions:
            self.file_manuelle.append(d['id'])
            self.evenement('info', f"Traitement manuel de {d['id']} demandé par {qui}")
        elif a == 'remplir':
            if ph == 'station':
                self.file_manuelle.append('__remplir__')
            else:
                self.evenement('alerte', 'Remplissage refusé : le robot doit être à la station')

    def evenement(self, niveau, texte, **extra):
        d = dict(niveau=niveau, texte=texte, t=round(self.t(), 2), **extra)
        self.pub_evt.publish(String(data=json.dumps(d)))
        (self.get_logger().warn if niveau == 'alerte' else self.get_logger().info)(texte)

    def publier_etat(self):
        e = dict(self.etat)
        e['cuve_ml'] = self.outil.get('cuve_ml')
        e['t'] = round(self.t(), 2)
        e['pause'] = self.pause
        e['arret_urgence'] = self.au
        e['rtk_ok'] = self.rtk_ok()
        e['passes_faites'] = sorted(self.passes_faites)
        e['file_manuelle'] = len(self.file_manuelle)
        e['retour'] = self.retour
        e['liaison_perdue'] = self.liaison_perdue
        self.pub_etat.publish(String(data=json.dumps(e)))

    # ------------------------------------------------------------------ outils temps et sécurité
    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def rtk_ok(self):
        if self.t_pose is None or time.monotonic() - self.t_pose > 1.0:
            return False
        return self.rtk.get('mode', 'fixe') == 'fixe'

    def attendre(self, duree):
        t0 = self.t()
        while self.t() - t0 < duree:
            self.verifier()
            time.sleep(0.01)

    def verifier(self):
        """Point de contrôle appelé dans toutes les boucles de la mission."""
        if not rclpy.ok():
            raise Arret()
        if self.en_manuel:
            if self.au:
                raise Interrompu()
            return
        if self.retour and self.etat['phase'] != 'retour' and not self.au and not self.pause:
            raise RetourStation()
        if self.au or self.pause or not self.rtk_ok():
            self.suspendre()

    def suspendre(self):
        phase = self.etat['phase']
        self.commande(0.0, 0.0)
        rtk_seul = not (self.au or self.pause)
        if rtk_seul:
            self.evenement('alerte', 'RTK fixé perdu : robot arrêté, aucun traitement sans position centimétrique')
        while rclpy.ok():
            if self.au:
                self.etat['phase'] = 'arret_urgence'
            elif self.pause:
                self.etat['phase'] = 'pause'
                self.traiter_file()
            elif not self.rtk_ok():
                self.etat['phase'] = 'attente_rtk'
            else:
                break
            if self.retour and not self.au and phase != 'retour':
                self.pause = False
                self.etat['phase'] = phase
                raise RetourStation()
            time.sleep(0.05)
        if rtk_seul:
            self.evenement('info', 'RTK fixé retrouvé : reprise automatique')
        self.etat['phase'] = phase

    def commande(self, v=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def arreter(self, duree=0.4):
        t0 = self.t()
        while self.t() - t0 < duree:
            self.commande(0.0, 0.0)
            time.sleep(0.02)

    def essieu(self):
        """Point de référence : centre de l'essieu moteur (pivot sans ripage)."""
        x, y, psi = self.pose
        return x + G.X_ESSIEU_AR * math.cos(psi), y + G.X_ESSIEU_AR * math.sin(psi), psi

    # ------------------------------------------------------------------ déplacements
    def pivoter(self, cap):
        """Rotation sur place (mode pivot) jusqu'au cap demandé."""
        phase = self.etat['phase']
        if phase != 'retour':
            self.etat['phase'] = 'pivot'
        while True:
            self.verifier()
            err = angle_norm(cap - self.pose[2])
            if abs(err) < math.radians(0.8):
                break
            w = math.copysign(borne(abs(err) * 1.5, 0.08, W_PIVOT), err)
            self.attendre_voie(0.0, w)
            self.commande(0.0, w)
            time.sleep(0.02)
        self.arreter(0.6)

    def suivre_ligne(self, xa, ya, cap, s_fin, v_nom, braquage_max):
        """Avance (Ackermann) le long de la droite passant par (xa, ya) de direction cap, jusqu'à ce que le centre
        du robot atteigne l'abscisse curviligne s_fin (mesurée depuis (xa, ya))."""
        ux, uy = math.cos(cap), math.sin(cap)
        while True:
            self.verifier()
            x, y, psi = self.pose
            s = (x - xa) * ux + (y - ya) * uy
            reste = s_fin - s
            if reste < 0.003:
                break
            ex, ey, _ = self.essieu()
            s_e = (ex - xa) * ux + (ey - ya) * uy
            # point visé sur la droite, LOOKAHEAD devant l'essieu
            px, py = xa + (s_e + LOOKAHEAD) * ux, ya + (s_e + LOOKAHEAD) * uy
            alpha = angle_norm(math.atan2(py - ey, px - ex) - psi)
            v = borne(reste * 1.2, 0.015, v_nom)
            kappa = 2 * math.sin(alpha) / LOOKAHEAD
            kappa = borne(kappa, -math.tan(braquage_max) / G.EMPATTEMENT, math.tan(braquage_max) / G.EMPATTEMENT)
            self.attendre_voie(v, v * kappa)
            self.commande(v, v * kappa)
            time.sleep(0.02)
        self.arreter(0.5)

    def aller_vers(self, x, y, cap, phase='tourniere'):
        """Tournière : pivote vers le point (centre de l'essieu), y roule en ligne droite, puis pivote au cap final.
        (x, y) est la position voulue du centre du robot."""
        ex_c, ey_c = x + G.X_ESSIEU_AR * math.cos(cap), y + G.X_ESSIEU_AR * math.sin(cap)
        ex, ey, _ = self.essieu()
        d = math.hypot(ex_c - ex, ey_c - ey)
        if d > 0.02:
            dirn = math.atan2(ey_c - ey, ex_c - ex)
            self.pivoter(dirn)
            ex, ey, _ = self.essieu()
            # on suit la droite essieu -> cible ; s_fin exprimé pour le centre du robot
            self.etat['phase'] = phase
            self.suivre_ligne(ex, ey, dirn, math.hypot(ex_c - ex, ey_c - ey) - G.X_ESSIEU_AR, V_TOURNIERE, G.BRAQUAGE_MAX)
        self.pivoter(cap)

    # ------------------------------------------------------------------ traitement
    def outil_action(self, **d):
        self.seq += 1
        d['seq'] = self.seq
        self.pub_outil.publish(String(data=json.dumps(d)))
        t0 = self.t()
        while self.outil.get('termine') != self.seq:
            self.verifier()
            if self.t() - t0 > 8.0:
                self.get_logger().error(f"outil : pas de réponse à l'action {d['action']}")
                return 'delai'
            time.sleep(0.01)
        return self.outil.get('resultat', 'ok')

    def traiter_plant(self, xr, yr, p, manuel=False):
        r = self.outil_action(action='viser', x=xr, y=yr)
        if r == 'arret_urgence':
            return
        if r != 'ok':
            self.get_logger().warn(f"{p['id']} : visée imparfaite ({r})")
        r = self.outil_action(action='pulveriser', ml=self.dose, id=p['id'])
        if r == 'arret_urgence':
            return
        self.traites[p['id']] = dict(classe=p.get('classe'), t=round(self.t(), 2), resultat=r)
        self.etat['traites'] = len(self.traites)
        self.evenement('traitement', f"{'Traitement manuel' if manuel else 'Traité'} {p['id']} "
                       f"({p.get('classe', '?')}, score {p.get('score', 0)}) : buse en "
                       f"({xr * 1000:+.0f}, {yr * 1000:+.0f}) mm, {self.dose:.0f} mL",
                       id=p['id'], classe=p.get('classe'), manuel=manuel)

    def traiter_arret(self):
        self.etat['phase'] = 'analyse'
        self.attendre(0.6)                     # images stables (robot immobile)
        x, y, psi = self.pose
        cibles = []
        for p in self.carte.values():
            if p['classe'] not in ('malade', 'debut') or p['id'] in self.traites:
                continue
            xr, yr = vers_repere_robot(p['x'], p['y'], x, y, psi)
            if abs(xr) <= G.COURSE_X + 0.002 and abs(yr) <= G.COURSE_Y + 0.002:
                cibles.append((xr, yr, p))
        if not cibles:
            return
        self.etat['phase'] = 'traitement'
        # ordre de visite : plus proche voisin depuis la position courante du chariot
        cx, cy = self.outil.get('x', 0.0), self.outil.get('y', 0.0)
        while cibles:
            k = min(range(len(cibles)), key=lambda i: math.hypot(cibles[i][0] - cx, cibles[i][1] - cy))
            xr, yr, p = cibles.pop(k)
            self.traiter_plant(xr, yr, p)
            cx, cy = xr, yr

    def traiter_file(self):
        """Demandes manuelles de l'opérateur (robot à l'arrêt : en attente, en pause ou à la station)."""
        while self.file_manuelle and not self.au:
            pid = self.file_manuelle.pop(0)
            self.en_manuel = True
            try:
                if pid == '__remplir__':
                    self.outil_action(action='remplir')
                    self.evenement('succes', f'Cuve remplie : {G.CUVE_ML:.0f} mL')
                    continue
                pos = self.positions.get(pid)
                if pos is None or self.pose is None:
                    continue
                if not self.rtk_ok():
                    self.evenement('alerte', f'Traitement de {pid} refusé : RTK fixé indisponible')
                    continue
                xr, yr = vers_repere_robot(pos[0], pos[1], *self.pose)
                if abs(xr) > G.COURSE_X + 0.002 or abs(yr) > G.COURSE_Y + 0.002:
                    self.evenement('alerte', f'Traitement de {pid} refusé : hors de portée du portique '
                                             f'({xr * 1000:+.0f}, {yr * 1000:+.0f}) mm')
                    continue
                p = dict(self.carte.get(pid) or {'id': pid, 'classe': 'inconnu', 'score': 0})
                self.traiter_plant(xr, yr, p, manuel=True)
                self.outil_action(action='repos')
            except Interrompu:
                pass
            finally:
                self.en_manuel = False

    # ------------------------------------------------------------------ mission complète
    def parcours(self):
        if self.etat['debut_s'] is None or self.etat['phase'] == 'terminee':
            self.etat['debut_s'] = round(self.t(), 2)
            self.etat.pop('duree_s', None)
            self.passes_faites.clear()
        s = self.semis
        passes = s.passes()
        self.evenement('info', f'Mission PR0 cran {self.cran} : {len(passes)} passes de 3 rangs, '
                               f'{s.nb_plants} plants par rang, arrêt tous les 3 plants')
        for k, yb in enumerate(passes):
            if k in self.passes_faites:
                continue
            self.etat['passe'] = k + 1
            sens = 1 if k % 2 == 0 else -1
            cap = 0.0 if sens > 0 else math.pi
            self.etat.update(y_passe=yb, cap_passe=cap)
            # indices des plants au centre de chaque arrêt (grilles 3 x 3)
            if sens > 0:
                centres = list(range(1, s.nb_plants + 2, 3))
                x_entree = s.plant_x(0) - X_SORTIE
                x_sortie = s.x_fin + X_SORTIE
            else:
                centres = list(range(s.nb_plants - 2, -3, -3))
                x_entree = s.x_fin + X_SORTIE
                x_sortie = s.plant_x(0) - X_SORTIE
            self.evenement('info', f'Passe {k + 1}/{len(passes)} : rangs {3 * k + 1} à {3 * k + 3}, '
                                   f'sens {"+X" if sens > 0 else "-X"}', passe=k + 1)
            self.aller_vers(x_entree, yb, cap)
            self.outil_action(action='repos')
            for j, c in enumerate(centres):
                self.etat.update(phase='rang', arret=j + 1)
                xc = s.plant_x(c)
                self.suivre_ligne(x_entree, yb, cap, abs(xc - x_entree), V_RANG, G.BRAQUAGE_SUIVI_RANG)
                self.traiter_arret()
            self.outil_action(action='repos')
            self.etat['phase'] = 'sortie'
            self.suivre_ligne(x_entree, yb, cap, abs(x_sortie - x_entree), V_RANG, G.BRAQUAGE_SUIVI_RANG)
            self.passes_faites.add(k)
        self.arreter(0.5)
        duree = self.t() - self.etat['debut_s']
        self.etat.update(phase='terminee', duree_s=round(duree, 1), arret=0)
        self.publier_etat()
        self.evenement('succes', f'Mission terminée en {duree / 60:.1f} min : {len(self.traites)} rosettes traitées, '
                                 f'cuve restante {self.outil.get("cuve_ml")} mL')

    def rentrer(self):
        """Retour à la station sans jamais pivoter dans les plants : sortie par l'avant sur la passe en cours,
        tournière jusqu'à l'axe de la passe 1, puis trajet en enjambant les rangs (roues dans les allées)."""
        self.etat['phase'] = 'retour'
        self.evenement('info', 'Retour à la station')
        s = self.semis
        self.outil_action(action='repos')
        x, y, psi = self.pose
        cap = 0.0 if math.cos(psi) >= 0 else math.pi
        x_min, x_max = s.plant_x(0) - X_SORTIE, s.x_fin + X_SORTIE
        yb = self.etat.get('y_passe')
        if yb is not None and x_min + 0.05 < x < x_max - 0.05 and abs(y - yb) < 0.08:
            x_fin = x_max if cap == 0.0 else x_min
            self.suivre_ligne(x, yb, cap, abs(x_fin - x), V_RANG, G.BRAQUAGE_SUIVI_RANG)
        x, y, psi = self.pose
        y_p1 = s.passes()[0]
        if x > s.x_fin / 2:
            self.aller_vers(x, y_p1, math.pi, phase='retour')
            self.suivre_ligne(x, y_p1, math.pi, x - STATION[0], V_TOURNIERE, G.BRAQUAGE_SUIVI_RANG)
            self.pivoter(STATION[2])
        else:
            self.aller_vers(STATION[0], STATION[1], STATION[2], phase='retour')
        self.retour = False
        self.etat.update(phase='station', arret=0)
        self.evenement('succes', 'PR0 à la station de recharge')

    def executer(self):
        while rclpy.ok() and (self.pose is None or not self.outil):
            time.sleep(0.1)
        if not self.lancer:
            self.get_logger().info('mission en attente : « Lancer » depuis la console (ou demarrer:=true)')
        t0 = self.t()
        while self.t() - t0 < 1.0 and rclpy.ok():
            time.sleep(0.02)
        while rclpy.ok():
            try:
                if self.retour:
                    self.rentrer()
                elif self.lancer:
                    self.lancer = False
                    self.parcours()
                else:
                    if self.etat['phase'] in ('pause', 'arret_urgence') and not (self.pause or self.au):
                        self.etat['phase'] = 'attente'
                    self.traiter_file()
                    time.sleep(0.1)
            except RetourStation:
                self.arreter(0.3)
            except Interrompu:
                pass


def main():
    rclpy.init()
    n = Mission()
    ex = SingleThreadedExecutor()   # rappels courts et non bloquants : le multi-fils de rclpy coûtait ~0,5 cœur à vide
    ex.add_node(n)
    fil = threading.Thread(target=ex.spin, daemon=True)
    fil.start()
    try:
        n.executer()
    except (KeyboardInterrupt, Arret):
        pass
    finally:
        try:
            n.arreter(0.2)
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
