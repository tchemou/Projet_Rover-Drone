#!/usr/bin/env python3
"""Habillage esthetique du rover (visuels seulement).

Lit model.sdf.avant_esthetique_2026-11-27 et ecrit model.sdf.
Ne touche ni aux collisions, ni aux masses, ni aux articulations, ni aux capteurs.
Regles :
- couleurs hors des plages HSV du detecteur (pas de vert, jaune ni rouge satures) ;
- dans un rayon > 0,12 m du LiDAR, rien ne coupe son plan de balayage (z = 0,121) ;
- les elements proches des cameras restent derriere leur plan proche (0,02 m).
"""
import math
import re
import sys

SRC, DST = sys.argv[1], sys.argv[2]


def mat(r, g, b, a=1.0, metal=0.0, rough=0.5, em=None):
    e = f"<emissive>{em[0]} {em[1]} {em[2]} 1</emissive>" if em else ""
    return (f"<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse>"
            f"<specular>0.35 0.35 0.35 1</specular>{e}"
            f"<pbr><metal><metalness>{metal}</metalness><roughness>{rough}</roughness></metal></pbr></material>")


IVOIRE = mat(0.90, 0.91, 0.89, rough=0.32)
GRAPHITE = mat(0.10, 0.11, 0.12, metal=0.3, rough=0.5)
GRAPHITE_MAT = mat(0.07, 0.075, 0.08, rough=0.8)
CANARD = mat(0.0, 0.48, 0.60, metal=0.2, rough=0.3)
CANARD_LED = mat(0.1, 0.75, 0.9, em=(0.1, 0.75, 0.9))
ALU = mat(0.70, 0.72, 0.74, metal=0.9, rough=0.25)
CAOUTCHOUC = mat(0.045, 0.045, 0.05, rough=0.95)
VERRE = mat(0.02, 0.03, 0.05, metal=0.3, rough=0.05)
PHARE = mat(0.85, 0.93, 1.0, em=(0.85, 0.93, 1.0))
AMBRE = mat(0.9, 0.22, 0.0, em=(0.75, 0.16, 0.0))
GYRO = mat(0.95, 0.3, 0.02, 0.9, rough=0.2, em=(0.7, 0.18, 0.0))
CUVE = mat(0.93, 0.95, 0.97, 0.32, rough=0.25)
BOUILLIE = mat(0.08, 0.4, 0.85, 0.92, rough=0.15)
BUSE_BLEUE = mat(0.1, 0.35, 0.85, rough=0.35)

n = [0]


def vis(nom, pose, geom, m):
    return (f'<visual name="{nom}"><pose>{" ".join(f"{v:.4f}" for v in pose)}</pose>'
            f"<geometry>{geom}</geometry>{m}</visual>\n")


def box(nom, x, y, z, sx, sy, sz, m, r=0, p=0, yw=0):
    return vis(nom, (x, y, z, r, p, yw), f"<box><size>{sx} {sy} {sz}</size></box>", m)


def cyl(nom, x, y, z, rad, l, m, r=0, p=0, yw=0):
    return vis(nom, (x, y, z, r, p, yw), f"<cylinder><radius>{rad}</radius><length>{l}</length></cylinder>", m)


def sph(nom, x, y, z, rad, m):
    return vis(nom, (x, y, z, 0, 0, 0), f"<sphere><radius>{rad}</radius></sphere>", m)


def rect_arrondi(nom, cx, cy, cz, L, W, H, r, m):
    """Pave a angles verticaux arrondis (vue de dessus en pilule)."""
    s = box(f"{nom}_a", cx, cy, cz, L, W - 2 * r, H, m) + box(f"{nom}_b", cx, cy, cz, L - 2 * r, W, H, m)
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        s += cyl(f"{nom}_c{i}", cx + sx * (L / 2 - r), cy + sy * (W / 2 - r), cz, r, H, m)
    return s


# ---------------------------------------------------------------- caisse (base_link)
CX = -0.064
caisse = ""
caisse += rect_arrondi("jupe", CX, 0, 0.016, 0.262, 0.228, 0.022, 0.03, GRAPHITE_MAT)
caisse += rect_arrondi("coque", CX, 0, 0.051, 0.270, 0.250, 0.048, 0.035, IVOIRE)
caisse += rect_arrondi("liseré", CX, 0, 0.031, 0.274, 0.254, 0.007, 0.037, CANARD)
caisse += rect_arrondi("pont", CX, 0, 0.0805, 0.250, 0.230, 0.011, 0.030, GRAPHITE)
caisse += rect_arrondi("pont_bord", CX, 0, 0.0868, 0.236, 0.216, 0.0015, 0.026, mat(0.16, 0.17, 0.18, rough=0.4))
# ailes au-dessus des roues
for cote, s in (("g", 1), ("d", -1)):
    y = 0.144 * s
    caisse += box(f"aile_haut_{cote}", 0.0, y, 0.0635, 0.075, 0.028, 0.005, CANARD)
    caisse += box(f"aile_av_{cote}", 0.049, y, 0.052, 0.033, 0.028, 0.005, CANARD, p=0.8)
    caisse += box(f"aile_ar_{cote}", -0.049, y, 0.052, 0.033, 0.028, 0.005, CANARD, p=-0.8)
    caisse += box(f"aile_patte_{cote}", 0.0, 0.128 * s, 0.063, 0.03, 0.008, 0.006, GRAPHITE)
# face avant : phares, bandeau LED, pare-chocs
for cote, s in (("g", 1), ("d", -1)):
    caisse += box(f"phare_boitier_{cote}", 0.072, 0.075 * s, 0.058, 0.003, 0.055, 0.018, GRAPHITE)
    caisse += box(f"phare_{cote}", 0.0745, 0.075 * s, 0.058, 0.002, 0.045, 0.011, PHARE)
    caisse += box(f"feu_ar_{cote}", -0.2005, 0.085 * s, 0.058, 0.003, 0.035, 0.010, AMBRE)
caisse += box("bandeau_led", 0.0725, 0, 0.066, 0.002, 0.07, 0.004, CANARD_LED)
caisse += box("pare_chocs", 0.078, 0, 0.020, 0.016, 0.20, 0.022, GRAPHITE_MAT)
caisse += box("pare_chocs_bande", 0.0865, 0, 0.020, 0.002, 0.19, 0.006, CANARD)
caisse += box("pare_chocs_ar", -0.206, 0, 0.020, 0.012, 0.18, 0.020, GRAPHITE_MAT)
caisse += box("trappe_batterie", -0.2, 0, 0.042, 0.002, 0.10, 0.018, GRAPHITE)
# roulettes arriere (decor, la physique garde ses spheres)
for cote, s in (("g", 1), ("d", -1)):
    caisse += box(f"roulette_chape_{cote}", -0.177, 0.064 * s, 0.003, 0.022, 0.018, 0.006, GRAPHITE)
    caisse += sph(f"roulette_{cote}", -0.177, 0.064 * s, -0.002, 0.008, CAOUTCHOUC)
# camera avant (camera_rgb_frame en 0.069 -0.047 0.107)
caisse += box("camera_av_boitier", 0.056, -0.047, 0.100, 0.022, 0.05, 0.026, GRAPHITE)
caisse += cyl("camera_av_bague", 0.0665, -0.047, 0.107, 0.011, 0.002, CANARD, p=1.5708)
caisse += cyl("camera_av_objectif", 0.068, -0.047, 0.107, 0.008, 0.004, VERRE, p=1.5708)
caisse += box("camera_av_ir", 0.0675, -0.047, 0.095, 0.002, 0.03, 0.004, VERRE)

# cuve sur portique de 4 colonnettes autour du LiDAR (a moins de 0,12 m : invisibles pour lui)
for i, (dx, dy) in enumerate([(0.05, 0.05), (0.05, -0.05), (-0.05, 0.05), (-0.05, -0.05)]):
    caisse += cyl(f"colonnette_{i}", CX + dx, dy, 0.114, 0.005, 0.056, ALU)
caisse += cyl("cuve_plateau", -0.085, 0, 0.1445, 0.075, 0.005, GRAPHITE)
caisse += cyl("cuve", -0.085, 0, 0.218, 0.068, 0.14, CUVE)
caisse += cyl("cuve_niveau", -0.085, 0, 0.195, 0.064, 0.088, BOUILLIE)
for i, z in enumerate((0.175, 0.262)):
    caisse += cyl(f"cuve_sangle_{i}", -0.085, 0, z, 0.0695, 0.007, GRAPHITE)
caisse += cyl("cuve_epaule", -0.085, 0, 0.292, 0.05, 0.008, CUVE)
caisse += cyl("cuve_bouchon", -0.085, 0, 0.303, 0.022, 0.016, CANARD)
caisse += box("cuve_jauge", -0.085 + 0.0675, 0.03, 0.218, 0.002, 0.008, 0.12, mat(0.95, 0.96, 0.97, 0.85))

# rampe (positions conservees : support en x=0, z=0.165 ; buses en y=+-0.215)
caisse += cyl("mat_rampe", 0.0, 0, 0.12, 0.011, 0.07, GRAPHITE)
caisse += box("rampe_support", 0.0, 0, 0.165, 0.035, 0.46, 0.02, ALU)
caisse += box("rampe_moyeu", 0.0, 0, 0.165, 0.04, 0.05, 0.024, GRAPHITE)
caisse += cyl("rampe_tuyau", 0.014, 0, 0.1785, 0.004, 0.40, CAOUTCHOUC, r=1.5708)
caisse += rect_arrondi("boitier_cmd", 0.004, 0, 0.195, 0.036, 0.09, 0.04, 0.008, IVOIRE)
caisse += box("boitier_cmd_led", 0.0225, 0, 0.205, 0.002, 0.05, 0.004, CANARD_LED)
caisse += box("boitier_cmd_grille", 0.0225, 0, 0.189, 0.002, 0.05, 0.014, GRAPHITE)
caisse += cyl("gyrophare_socle", 0.004, 0, 0.219, 0.014, 0.008, GRAPHITE)
caisse += cyl("gyrophare", 0.004, 0, 0.232, 0.012, 0.018, GYRO)
caisse += sph("gyrophare_dome", 0.004, 0, 0.241, 0.012, GYRO)
for cote, s in (("g", 1), ("d", -1)):
    caisse += box(f"bras_{cote}", 0.0, 0.19 * s, 0.165, 0.03, 0.07, 0.03, CANARD)
    caisse += cyl(f"buse_{cote}", 0.0, 0.215 * s, 0.135, 0.012, 0.06, ALU)
    caisse += cyl(f"buse_bague_{cote}", 0.0, 0.215 * s, 0.112, 0.0125, 0.004, CANARD)
    caisse += cyl(f"pointe_{cote}", 0.0, 0.215 * s, 0.1, 0.006, 0.025, BUSE_BLEUE)
    # cameras laterales (capteurs en 0.04 +-0.13 0.15, inclines de 0.35 rad)
    caisse += box(f"cam_{cote}_boitier", 0.04, 0.117 * s, 0.15, 0.03, 0.022, 0.022, GRAPHITE, r=-0.35 * s)
    caisse += cyl(f"cam_{cote}_objectif", 0.04, 0.1295 * s, 0.1496, 0.008, 0.003, VERRE, r=-(1.5708 + 0.35) * s)
    caisse += box(f"cam_{cote}_patte", 0.022, 0.117 * s, 0.162, 0.012, 0.012, 0.008, GRAPHITE)
# antenne GNSS
caisse += cyl("mat_antenne", -0.12, 0.1, 0.178, 0.004, 0.184, GRAPHITE)
caisse += cyl("antenne_bague", -0.12, 0.1, 0.2715, 0.025, 0.003, GRAPHITE)
caisse += cyl("antenne_gnss", -0.12, 0.1, 0.277, 0.024, 0.009, IVOIRE)
caisse += sph("antenne_dome", -0.12, 0.1, 0.279, 0.02, IVOIRE)

# ---------------------------------------------------------------- LiDAR (base_scan)
lidar = ""
lidar += cyl("lidar_socle", CX, 0, 0.092, 0.036, 0.012, GRAPHITE)
lidar += cyl("lidar_corps", CX, 0, 0.108, 0.034, 0.02, mat(0.12, 0.13, 0.14, metal=0.5, rough=0.2))
lidar += cyl("lidar_fenetre", CX, 0, 0.122, 0.0335, 0.008, VERRE)
lidar += cyl("lidar_chapeau", CX, 0, 0.131, 0.034, 0.01, CANARD)

# ---------------------------------------------------------------- roues


def roue(cote, y):
    s, zc = "", 0.023
    s += cyl(f"pneu_{cote}", 0, y, zc, 0.033, 0.02, CAOUTCHOUC, r=-1.5708)
    s += cyl(f"jante_{cote}", 0, y, zc, 0.023, 0.0205, ALU, r=-1.5708)
    s += cyl(f"jante_creux_{cote}", 0, y, zc, 0.019, 0.0207, GRAPHITE, r=-1.5708)
    for k in range(3):
        s += box(f"rayon_{cote}_{k}", 0, y, zc, 0.040, 0.0209, 0.006, ALU, p=k * math.pi / 3)
    s += cyl(f"moyeu_{cote}", 0, y, zc, 0.008, 0.0215, CANARD, r=-1.5708)
    for k in range(14):
        a = 2 * math.pi * k / 14
        s += box(f"crampon_{cote}_{k}", 0.0325 * math.cos(a), y, zc + 0.0325 * math.sin(a),
                 0.007, 0.019, 0.004, CAOUTCHOUC, p=math.pi / 2 - a)
    return s


sdf = open(SRC, encoding="utf-8").read()


def remplace(motif, nouveau):
    global sdf
    sdf, k = re.subn(motif, lambda _m: nouveau, sdf, count=1, flags=re.S)
    assert k == 1, motif


remplace(r'<visual name="base_visual">.*?</visual>\s*<visual name="cuve">.*?<visual name="antenne_gnss">.*?</visual>', caisse)
remplace(r'<visual name="lidar_sensor_visual">.*?</visual>', lidar)
remplace(r'<visual name="wheel_left_visual">.*?</visual>', roue("g", 0.144))
remplace(r'<visual name="wheel_right_visual">.*?</visual>', roue("d", -0.144))
sdf = sdf.replace("liseré", "lisere")
open(DST, "w", encoding="utf-8").write(sdf)
print("visuels :", sdf.count("<visual "))
