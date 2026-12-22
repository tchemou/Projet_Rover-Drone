"""Cotes gelées du PR0 (Prototype 0, Rév. C) utilisées par les nœuds.

Source : « PR0 Étape 0 — Contraintes et dimensionnement » et « PR0 Étape 1 — Préparation SolidWorks »,
pr0.urdf (SW2URDF). Repère REP-103 : +X avant, +Y gauche, +Z haut, origine au sol au centre du robot.
"""
import math

# Train roulant (Point 4) : 4 roues identiques Ø120 x 30, Ackermann + pivot ±60°
EMPATTEMENT = 0.350                 # E : essieu moteur AR à X = -0.175, essieu directeur AV à X = +0.175
VOIE = 0.450                        # V : roues à Y = ±0.225
X_ESSIEU_AR = -0.175
R_ROUE = 0.060
BRAQUAGE_MAX = math.radians(60.0)
BRAQUAGE_SUIVI_RANG = math.radians(10.0)       # |δ| <= 10° en suivi de rang (roue dans l'allée)
ANGLE_PIVOT = math.atan2(EMPATTEMENT, VOIE / 2)   # 57,26° : rotation pure autour du centre de l'essieu moteur
# JGY-370 12 V 40 tr/min : 4,19 rad/s -> 0,251 m/s au sol
OMEGA_ROUE_MAX = 40 * 2 * math.pi / 60
V_MAX = OMEGA_ROUE_MAX * R_ROUE

# Portique CoreXY (Point 6) : course X = 180 mm (±90), Y = 340 mm (±170)
COURSE_X = 0.090
COURSE_Y = 0.170
V_PORTIQUE = 0.25

# Empilement vertical (Point 2) : 2 crans, jet = 70 mm constant
CRANS = {
    'T3': dict(h_plante=0.230, z_gantry=0.350, z_buse=0.300, z_cam=0.346),
    'T1': dict(h_plante=0.170, z_gantry=0.290, z_buse=0.240, z_cam=0.286),
}
DISTANCE_JET = 0.070
ANGLE_CONE_BUSE = math.radians(80.0)          # empreinte Ø ~117 mm à 70 mm

# Caméra RPi Camera 3 Wide SC0874 sous P01_AV : X = +0.201, axe optique incliné de 25° vers l'arrière
CAM_X = 0.201
CAM_INCLINAISON = math.radians(25.0)
CAM_HFOV = math.radians(102.0)
CAM_LARGEUR, CAM_HAUTEUR = 1280, 720

# Culture (Point 1) : similitude 1:3
INTER_RANG = 0.150
PAS_PLANTS = 0.200 / 3.0

# Hydraulique (Points 5 et 7) : cuve 0,55 L, pompe 12 V ON/OFF, 2 à 4 mL par plant (3 nominal)
CUVE_ML = 550.0
DOSE_ML = 3.0
DEBIT_POMPE_ML_S = 25.0             # mini-pompe 12 V ~1,5 L/min
LATENCE_POMPE_S = 0.15


def braquages_ackermann(v, omega):
    """Angles des roues avant (gauche, droite) et vitesses des roues arrière (gauche, droite) en m/s.

    v : vitesse du centre de l'essieu moteur (m/s), omega : vitesse de lacet (rad/s).
    """
    if abs(omega) < 1e-6:
        return 0.0, 0.0, v, v
    R = v / omega                                  # rayon signé du centre de l'essieu moteur
    d_g = math.atan2(EMPATTEMENT, R - VOIE / 2)
    d_d = math.atan2(EMPATTEMENT, R + VOIE / 2)
    # ramène dans ]-90°, 90°] (marche arrière ou rayon négatif)
    d_g = (d_g + math.pi / 2) % math.pi - math.pi / 2
    d_d = (d_d + math.pi / 2) % math.pi - math.pi / 2
    return d_g, d_d, omega * (R - VOIE / 2), omega * (R + VOIE / 2)
