#!/usr/bin/env python3
"""Génère les fichiers Gazebo du PR0 (Prototype 0, Rév. C) à partir de la CAO SolidWorks.

Sorties (dans le paquet pr0_sim) :
  models/pr0_T3, models/pr0_T1   modèle SDF du rover (maillages colorés issus du STEP, masses et
                                 inerties de pr0.urdf, capteurs, systèmes Gazebo de commande)
  urdf/pr0_T3.urdf, pr0_T1.urdf  description pour robot_state_publisher / RViz
  models/pr0_betterave_*         6 plants (sain / début / malade) à l'échelle 1:3
  models/pr0_jet, pr0_trace      cône de pulvérisation et trace d'eau (créés pendant la mission)
  worlds/parcelle_pr0_T3.sdf     piste de démonstration 1:3 (9 rangs à 150 mm, pas de 67 mm)
  worlds/verite_terrain_T3.json  état réel de chaque plant (utilisé seulement par le nœud bilan)

Toutes les cotes viennent de « PR0 Étape 0 - Contraintes et dimensionnement » et de
« PR0 Étape 1 - Préparation SolidWorks » (repère REP-103 : +X avant, +Y gauche, +Z haut, sol Z = 0).

Usage : generer.py [dossier_maillages]   (défaut : ~/.pr0_outils/travail, voir regenerer_maillages.sh)
"""
import json
import math
import os
import random
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decor_pr0  # noqa: E402

ICI = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(ICI)
MAILLAGES = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/.pr0_outils/travail')
AGRI = os.path.expanduser('~/turtlebot3_ws/src/agri_sim/models')   # textures de plants et de sol réutilisées

# ------------------------------------------------------------------------------------------------
# Cotes gelées du PR0 (Étape 0 / Étape 1, Rév. C)
# ------------------------------------------------------------------------------------------------
CRANS = {
    # cran : hauteur plante max, Z articulation portique, Z caméra
    'T3': dict(h_plante=0.230, z_gantry=0.350, z_cam=0.346, com_z=0.237620),
    'T1': dict(h_plante=0.170, z_gantry=0.290, z_cam=0.286, com_z=0.210520),
}
INTER_RANG = 0.150          # 450 mm / 3
PAS = 0.200 / 3.0           # 200 mm / 3 = 66,7 mm
CAM_X = 0.201
CAM_TANGAGE = math.radians(90.0 + 25.0)   # axe optique incliné de 25° vers l'arrière (vers le centre de la grille)
CAM_HFOV = math.radians(102.0)            # RPi Camera 3 Wide SC0874 : 102° x 67°
# LiDAR 2D RPLIDAR A1 (Ø 70 x 41 mm) posé sur le cadre haut, à l'avant : son plan de balayage passe 80 mm au-dessus de
# l'articulation du portique, donc au-dessus de tout le robot (point le plus haut : z_gantry + 44 mm) et des plants
LIDAR_X = 0.170
LIDAR_SOCLE = 0.045         # dessous du LiDAR au-dessus de z_gantry
LIDAR_PLAN = 0.080          # plan de balayage au-dessus de z_gantry

# Masses et inerties : pr0.urdf (export SW2URDF, bilan_cao_pr0.json)
INERTIE = {
    'base_link': (6.5321050, (-0.053747, 0.012103, None), (3.50557334e-01, 2.25587542e-01, 4.02265719e-01)),
    'wheel': (0.18, (0, 0, 0), (1.88391100e-04, 3.49782100e-04, 1.88391100e-04)),
    'fork': (0.0485110, (0, 0, -0.028977), (4.00432000e-05, 5.84951000e-05, 4.01642000e-05)),
    'gantry_bridge_link': (0.9692200, (0, 0, -0.007623), (2.90217589e-02, 1.02531460e-03, 2.97373148e-02)),
    'nozzle_carriage_link': (0.2136580, (0.000001, -0.000139, -0.001779), (1.03127900e-04, 1.83100700e-04, 2.12547400e-04)),
}


def f(v):
    return ' '.join(f'{x:.6g}' for x in v)


def inertiel(nom, com_z=None):
    cle = 'wheel' if nom.startswith('wheel') else 'fork' if nom.startswith('steer') else nom
    m, com, i = INERTIE[cle]
    com = (com[0], com[1], com_z if com[2] is None else com[2])
    return (f'<inertial><pose>{f(com)} 0 0 0</pose><mass>{m}</mass><inertia><ixx>{i[0]}</ixx><ixy>0</ixy><ixz>0</ixz>'
            f'<iyy>{i[1]}</iyy><iyz>0</iyz><izz>{i[2]}</izz></inertia></inertial>')


def materiau(rgb, alpha=1.0, metal=0.0, rugosite=0.55):
    """Matériau PBR (moteur ogre2) : alu anodisé, acier chromé, laiton, PETG satiné, caoutchouc."""
    r, g, b = rgb
    spec = 0.6 if metal > 0.5 else 0.25
    return (f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} {alpha}</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} {alpha}</diffuse>'
            f'<specular>{spec} {spec} {spec} 1</specular><pbr><metal><metalness>{metal}</metalness>'
            f'<roughness>{rugosite}</roughness></metal></pbr></material>')


def visuels_lien(cran, lien, visuels, modele):
    out = []
    for k, v in enumerate(visuels[lien]):
        alpha = v.get('alpha', 1.0)
        transp = f'<transparency>{1 - alpha:.2f}</transparency>' if alpha < 1 else ''
        out.append(f'<visual name="v{k}"><geometry><mesh><uri>model://{modele}/meshes/{v["fichier"]}</uri>'
                   f'</mesh></geometry>{materiau(v["rgb"], alpha, v.get("metal", 0.0), v.get("rugosite", 0.55))}{transp}'
                   f'<cast_shadows>{"false" if alpha < 1 else "true"}</cast_shadows></visual>')
    return '\n'.join(out)


ROUES = {
    # lien : (pose du lien dans le repère robot, parent, joint)
    'wheel_left_link': ((-0.175, 0.225, 0.060), 'base_link', 'joint_wheel_left'),
    'wheel_right_link': ((-0.175, -0.225, 0.060), 'base_link', 'joint_wheel_right'),
    'wheel_front_left_link': ((0.175, 0.225, 0.060), 'steer_fork_left_link', 'joint_wheel_front_left'),
    'wheel_front_right_link': ((0.175, -0.225, 0.060), 'steer_fork_right_link', 'joint_wheel_front_right'),
}
FOURCHES = {
    'steer_fork_left_link': ((0.175, 0.225, 0.136), 'joint_steer_left'),
    'steer_fork_right_link': ((0.175, -0.225, 0.136), 'joint_steer_right'),
}

ROUE_SURFACE = ('<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode><bullet><friction>0.9</friction>'
                '</bullet></friction><contact><ode><kp>2e5</kp><kd>50</kd><min_depth>0.0005</min_depth></ode></contact></surface>')


def modele_sdf(cran):
    c = CRANS[cran]
    modele = f'pr0_{cran}'
    visuels = json.load(open(os.path.join(MAILLAGES, f'mesh_{cran}', 'visuels.json')))
    zc = c['z_cam']
    L = [f'<?xml version="1.0"?>\n<sdf version="1.9">\n<model name="pr0">\n'
         f'<!-- PR0 (Prototype 0) Rév. C, cran {cran} (h_plante = {c["h_plante"] * 1000:.0f} mm, '
         f'Z_buse = {(c["z_gantry"] - 0.05) * 1000:.0f} mm). Généré par outils/generer.py : ne pas éditer à la main. -->']
    # --- châssis fixe ---
    L.append(f'<link name="base_link">{inertiel("base_link", c["com_z"])}')
    L.append(visuels_lien(cran, 'base_link', visuels, modele))
    # collisions simplifiées (les maillages ne servent qu'à l'affichage)
    boites = {
        'cadre_haut': ((0, 0, c['z_gantry'] + 0.02), (0.44, 0.48, 0.04)),
        'batterie': ((-0.03, -0.225, 0.0825), (0.16, 0.042, 0.085)),
        'cuve_pompe': ((-0.098, 0.225, 0.150), (0.18, 0.046, 0.18)),
        'longeron_g': ((-0.04, 0.225, 0.135), (0.35, 0.02, 0.02)),
        'longeron_d': ((-0.04, -0.225, 0.135), (0.35, 0.02, 0.02)),
    }
    for n, (p, s) in boites.items():
        L.append(f'<collision name="{n}"><pose>{f(p)} 0 0 0</pose><geometry><box><size>{f(s)}</size></box></geometry></collision>')
    L.append(f'''<sensor name="camera_sc0874" type="camera">
  <!-- RPi Camera Module 3 Wide (SC0874) sous la traverse avant P01_AV : 102° x 67°, axe incliné de 25° vers l'arrière -->
  <pose>{CAM_X} 0 {zc} 0 {CAM_TANGAGE:.6f} 0</pose>
  <always_on>true</always_on><update_rate>10</update_rate><visualize>false</visualize>
  <topic>/pr0/camera/image_raw</topic>
  <camera name="sc0874"><camera_info_topic>/pr0/camera/camera_info</camera_info_topic>
    <horizontal_fov>{CAM_HFOV:.6f}</horizontal_fov>
    <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
    <clip><near>0.03</near><far>8</far></clip>
    <noise><type>gaussian</type><mean>0</mean><stddev>0.004</stddev></noise>
  </camera>
</sensor>
<sensor name="imu_mpu6050" type="imu">
  <pose>-0.22 0 0.32 0 0 0</pose><always_on>true</always_on><update_rate>50</update_rate><topic>/pr0/imu</topic>
</sensor>
{lidar(c)}
</link>''')
    # --- roues arrière motrices (JGY-370) ---
    for lien in ('wheel_left_link', 'wheel_right_link'):
        p, parent, joint = ROUES[lien]
        L.append(roue(lien, p, modele, visuels))
        L.append(f'''<joint name="{joint}" type="revolute"><parent>{parent}</parent><child>{lien}</child>
  <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper><effort>1.5</effort><velocity>4.4</velocity></limit>
  <dynamics><damping>0.05</damping><friction>0.0</friction></dynamics></axis></joint>''')
    # --- direction avant : fourches (DS3218) + roues directrices ---
    for fourche, (p, joint) in FOURCHES.items():
        L.append(f'<link name="{fourche}"><pose>{f(p)} 0 0 0</pose>{inertiel(fourche)}')
        L.append(visuels_lien(cran, fourche, visuels, modele) + '</link>')
        L.append(f'''<joint name="{joint}" type="revolute"><parent>base_link</parent><child>{fourche}</child>
  <axis><xyz>0 0 1</xyz><limit><lower>-1.0472</lower><upper>1.0472</upper><effort>2.0</effort><velocity>6.0</velocity></limit>
  <dynamics><damping>0.02</damping><friction>0.0</friction></dynamics></axis></joint>''')
    for lien in ('wheel_front_left_link', 'wheel_front_right_link'):
        p, parent, joint = ROUES[lien]
        L.append(roue(lien, p, modele, visuels))
        L.append(f'''<joint name="{joint}" type="revolute"><parent>{parent}</parent><child>{lien}</child>
  <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit>
  <dynamics><damping>0.005</damping><friction>0.0</friction></dynamics></axis></joint>''')
    # --- portique CoreXY : traverse X (SA08) puis chariot buse Y (SA09) ---
    zg = c['z_gantry']
    for lien, parent, joint, axe, course, effort in (
            ('gantry_bridge_link', 'base_link', 'joint_gantry_x', '1 0 0', 0.090, 20.0),
            ('nozzle_carriage_link', 'gantry_bridge_link', 'joint_carriage_y', '0 1 0', 0.170, 15.0)):
        L.append(f'<link name="{lien}"><pose>0 0 {zg} 0 0 0</pose>{inertiel(lien)}')
        L.append(visuels_lien(cran, lien, visuels, modele) + '</link>')
        L.append(f'''<joint name="{joint}" type="prismatic"><parent>{parent}</parent><child>{lien}</child>
  <axis><xyz>{axe}</xyz><limit><lower>-{course}</lower><upper>{course}</upper><effort>{effort}</effort><velocity>0.25</velocity></limit>
  <dynamics><damping>0.5</damping><friction>0.2</friction></dynamics></axis></joint>''')
    L.append('<frame name="nozzle_tip" attached_to="nozzle_carriage_link"><pose relative_to="nozzle_carriage_link">0 0 -0.050 0 0 0</pose></frame>')
    # --- systèmes Gazebo ---
    L.append('''<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
  <topic>/pr0/joint_states</topic><update_rate>100</update_rate></plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
  <odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame><dimensions>3</dimensions>
  <odom_publish_frequency>50</odom_publish_frequency><odom_topic>/pr0/odom_verite</odom_topic><tf_topic>/pr0/tf_verite</tf_topic>
</plugin>''')
    for j in ('joint_wheel_left', 'joint_wheel_right'):
        # JGY-370 12 V 40 tr/min : vitesse imposée, couple limité par <effort> (1,5 N.m)
        L.append(f'''<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
  <joint_name>{j}</joint_name><topic>/pr0/cmd/{j}</topic><initial_velocity>0</initial_velocity></plugin>''')
    for j, p, vmax, tol in (('joint_steer_left', 12.0, 5.0, 0.0), ('joint_steer_right', 12.0, 5.0, 0.0),
                            ('joint_gantry_x', 10.0, 0.25, 0.0), ('joint_carriage_y', 10.0, 0.25, 0.0)):
        L.append(f'''<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
  <joint_name>{j}</joint_name><topic>/pr0/cmd/{j}</topic><use_velocity_commands>true</use_velocity_commands>
  <p_gain>{p}</p_gain><i_gain>0</i_gain><d_gain>0</d_gain><cmd_max>{vmax}</cmd_max><cmd_min>-{vmax}</cmd_min></plugin>''')
    L.append('</model>\n</sdf>\n')
    return '\n'.join(L)


def roue(lien, p, modele, visuels):
    return (f'<link name="{lien}"><pose>{f(p)} 0 0 0</pose>{inertiel(lien)}'
            f'{visuels_lien(None, lien, visuels, modele)}'
            f'<collision name="pneu"><pose>0 0 0 {math.pi / 2:.6f} 0 0</pose><geometry><cylinder><radius>0.060</radius>'
            f'<length>0.030</length></cylinder></geometry>{ROUE_SURFACE}</collision></link>')


def lidar(c):
    """RPLIDAR A1 : visuel (socle + tête tournante) et capteur gpu_lidar 360°, 10 Hz, 0,15 à 12 m."""
    zs, zp = c['z_gantry'] + LIDAR_SOCLE, c['z_gantry'] + LIDAR_PLAN
    noir = '<material><ambient>0.06 0.06 0.07 1</ambient><diffuse>0.06 0.06 0.07 1</diffuse></material>'
    return f'''<visual name="lidar_socle"><pose>{LIDAR_X} 0 {zs + 0.012:.3f} 0 0 0</pose><geometry><box><size>0.098 0.070 0.024</size></box></geometry>{noir}</visual>
<visual name="lidar_tete"><pose>{LIDAR_X} 0 {zs + 0.031:.3f} 0 0 0</pose><geometry><cylinder><radius>0.035</radius><length>0.016</length></cylinder></geometry>{noir}</visual>
<sensor name="lidar_rplidar_a1" type="gpu_lidar">
  <!-- RPLIDAR A1 : 360°, 1° de résolution, 10 tours/s, portée 0,15 à 12 m ; plan à {zp * 1000:.0f} mm, au-dessus des plants -->
  <pose>{LIDAR_X} 0 {zp:.3f} 0 0 0</pose>
  <always_on>true</always_on><update_rate>10</update_rate><visualize>false</visualize>
  <topic>/pr0/lidar/scan</topic><gz_frame_id>lidar_link</gz_frame_id>
  <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.141593</min_angle><max_angle>3.124139</max_angle></horizontal>
    <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical></scan>
    <range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
    <noise><type>gaussian</type><mean>0</mean><stddev>0.005</stddev></noise></lidar>
</sensor>'''


def urdf(cran):
    """URDF pour robot_state_publisher (mêmes liaisons que pr0.urdf, visuels colorés)."""
    c = CRANS[cran]
    modele = f'pr0_{cran}'
    visuels = json.load(open(os.path.join(MAILLAGES, f'mesh_{cran}', 'visuels.json')))
    L = ['<?xml version="1.0"?>', f'<!-- PR0 Rév. C cran {cran} : généré par outils/generer.py -->', '<robot name="pr0">']
    for lien in visuels:
        L.append(f'<link name="{lien}">')
        for v in visuels[lien]:
            r, g, b = v['rgb']
            L.append(f'  <visual><geometry><mesh filename="package://pr0_sim/models/{modele}/meshes/{v["fichier"]}" '
                     f'/></geometry><material name="c_{r:.3f}_{g:.3f}_{b:.3f}">'
                     f'<color rgba="{r:.3f} {g:.3f} {b:.3f} {v.get("alpha", 1.0)}"/></material></visual>')
        L.append('</link>')
    for n in ('camera_link', 'nozzle_tip_link', 'imu_link', 'lidar_link'):
        L.append(f'<link name="{n}"/>')
    zg = c['z_gantry']
    joints = [
        ('joint_wheel_left', 'continuous', 'base_link', 'wheel_left_link', '-0.175 0.225 0.060', '0 1 0', ''),
        ('joint_wheel_right', 'continuous', 'base_link', 'wheel_right_link', '-0.175 -0.225 0.060', '0 1 0', ''),
        ('joint_steer_left', 'revolute', 'base_link', 'steer_fork_left_link', '0.175 0.225 0.136', '0 0 1',
         '<limit lower="-1.0472" upper="1.0472" effort="2.0" velocity="6.0"/>'),
        ('joint_steer_right', 'revolute', 'base_link', 'steer_fork_right_link', '0.175 -0.225 0.136', '0 0 1',
         '<limit lower="-1.0472" upper="1.0472" effort="2.0" velocity="6.0"/>'),
        ('joint_wheel_front_left', 'continuous', 'steer_fork_left_link', 'wheel_front_left_link', '0 0 -0.076', '0 1 0', ''),
        ('joint_wheel_front_right', 'continuous', 'steer_fork_right_link', 'wheel_front_right_link', '0 0 -0.076', '0 1 0', ''),
        ('joint_gantry_x', 'prismatic', 'base_link', 'gantry_bridge_link', f'0 0 {zg}', '1 0 0',
         '<limit lower="-0.090" upper="0.090" effort="20" velocity="0.25"/>'),
        ('joint_carriage_y', 'prismatic', 'gantry_bridge_link', 'nozzle_carriage_link', '0 0 0', '0 1 0',
         '<limit lower="-0.170" upper="0.170" effort="15" velocity="0.25"/>'),
    ]
    for n, t, p, ch, xyz, axe, lim in joints:
        L.append(f'<joint name="{n}" type="{t}"><parent link="{p}"/><child link="{ch}"/>'
                 f'<origin xyz="{xyz}" rpy="0 0 0"/><axis xyz="{axe}"/>{lim}</joint>')
    L.append('<joint name="joint_nozzle_tip" type="fixed"><parent link="nozzle_carriage_link"/><child link="nozzle_tip_link"/>'
             '<origin xyz="0 0 -0.050" rpy="0 0 0"/></joint>')
    L.append(f'<joint name="joint_camera_optical" type="fixed"><parent link="base_link"/><child link="camera_link"/>'
             f'<origin xyz="{CAM_X} 0 {c["z_cam"]}" rpy="2.705260 0.0 -1.570796"/></joint>')
    L.append('<joint name="joint_imu" type="fixed"><parent link="base_link"/><child link="imu_link"/>'
             '<origin xyz="-0.22 0 0.32" rpy="0 0 0"/></joint>')
    L.append(f'<joint name="joint_lidar" type="fixed"><parent link="base_link"/><child link="lidar_link"/>'
             f'<origin xyz="{LIDAR_X} 0 {zg + LIDAR_PLAN:.3f}" rpy="0 0 0"/></joint>')
    L.append('</robot>\n')
    return '\n'.join(L)


# ------------------------------------------------------------------------------------------------
# Plants 1:3 et piste de démonstration
# ------------------------------------------------------------------------------------------------
PLANTS = ['saine_a', 'saine_b', 'debut_a', 'debut_b', 'malade_a', 'malade_b']
DIAMETRE_ROSETTE = 0.150      # couvert fermé BBCH 39 : rosettes jointives d'un rang à l'autre


def boite_obj(chemin):
    xs, ys, zs = [], [], []
    for l in open(chemin):
        if l.startswith('v '):
            a = l.split()
            xs.append(float(a[1])); ys.append(float(a[2])); zs.append(float(a[3]))
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def taches_lesions(src, dst, facteur=2.0):
    """Similitude 1:3 : les feuilles sont 3 fois plus petites mais les lésions de cercosporiose gardent leur
    taille réelle (1 à 4 mm, Étape 0 point 0). On agrandit donc les taches de la texture « début »."""
    import cv2
    import numpy as np
    im = cv2.imread(src)
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    tache = (((h < 12) | (h > 165)) & (s > 80) & (v > 30)).astype(np.uint8) * 255
    tache = cv2.morphologyEx(tache, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, _, st, cen = cv2.connectedComponentsWithStats(tache)
    out = im.copy()
    for i in range(1, n):
        r = 0.5 * max(st[i, 2], st[i, 3]) * facteur
        c = (int(cen[i][0]), int(cen[i][1]))
        cv2.circle(out, c, int(round(r)), (28, 32, 120), -1, cv2.LINE_AA)            # anneau brun-rouge
        cv2.circle(out, c, int(round(r * 0.55)), (105, 115, 125), -1, cv2.LINE_AA)   # centre gris (nécrose)
    cv2.imwrite(dst, out)


def modeles_plants():
    infos = {}
    for p in PLANTS:
        src = os.path.join(AGRI, f'betterave_{p}', 'meshes')
        dst = os.path.join(PKG, 'models', f'pr0_betterave_{p}')
        os.makedirs(os.path.join(dst, 'meshes'), exist_ok=True)
        shutil.copy(os.path.join(src, 'plant.obj'), os.path.join(dst, 'meshes', 'plant.obj'))
        tex = f'feuille_betterave_{p}.png'
        if p.startswith('debut'):
            taches_lesions(os.path.join(src, tex), os.path.join(dst, 'meshes', tex))
        else:
            shutil.copy(os.path.join(src, tex), os.path.join(dst, 'meshes', tex))
        bx, by, bz = boite_obj(os.path.join(dst, 'meshes', 'plant.obj'))
        infos[p] = dict(centre=((bx[0] + bx[1]) / 2, (by[0] + by[1]) / 2), largeur=max(bx[1] - bx[0], by[1] - by[0]),
                        hauteur=bz[1], texture=tex)
        with open(os.path.join(dst, 'model.config'), 'w') as fc:
            fc.write(f'<?xml version="1.0"?>\n<model><name>pr0_betterave_{p}</name><version>1.0</version>'
                     f'<sdf version="1.9">model.sdf</sdf><description>Betterave {p} (maillage du projet Vigie, '
                     f'mise à l\'échelle 1:3 dans le monde)</description></model>\n')
        with open(os.path.join(dst, 'model.sdf'), 'w') as fs:
            fs.write(f'<?xml version="1.0"?>\n<sdf version="1.9"><model name="pr0_betterave_{p}"><static>true</static>'
                     f'<link name="link"><visual name="plant"><geometry><mesh><uri>model://pr0_betterave_{p}/meshes/plant.obj'
                     f'</uri></mesh></geometry></visual></link></model></sdf>\n')
    return infos


def modeles_outils():
    """Cône de jet (buse 80°, 70 mm) et trace d'eau laissée sur la rosette traitée."""
    h = 0.070
    r = h * math.tan(math.radians(40))
    for nom, sdf in (
            ('pr0_jet', f'<link name="link"><visual name="cone"><pose>0 0 {-h / 2:.4f} 0 0 0</pose><geometry><cone>'
                        f'<radius>{r:.4f}</radius><length>{h}</length></cone></geometry><material><ambient>0.55 0.8 1 0.45</ambient>'
                        f'<diffuse>0.55 0.8 1 0.45</diffuse><emissive>0.15 0.3 0.45 1</emissive></material>'
                        f'<transparency>0.55</transparency><cast_shadows>false</cast_shadows></visual></link>'),
            ('pr0_trace', '<link name="link"><visual name="disque"><geometry><cylinder><radius>0.022</radius><length>0.003'
                          '</length></cylinder></geometry><material><ambient>0.1 0.45 1 0.8</ambient><diffuse>0.1 0.45 1 0.8'
                          '</diffuse><emissive>0.05 0.25 0.6 1</emissive></material><transparency>0.2</transparency>'
                          '<cast_shadows>false</cast_shadows></visual></link>')):
        d = os.path.join(PKG, 'models', nom)
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, 'model.config'), 'w').write(
            f'<?xml version="1.0"?>\n<model><name>{nom}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
        open(os.path.join(d, 'model.sdf'), 'w').write(
            f'<?xml version="1.0"?>\n<sdf version="1.9"><model name="{nom}"><static>true</static>{sdf}</model></sdf>\n')


def sol():
    """Sol : terre de la piste + herbe autour (textures du projet Vigie)."""
    d = os.path.join(PKG, 'models', 'pr0_sol')
    os.makedirs(os.path.join(d, 'meshes'), exist_ok=True)
    shutil.copy(os.path.join(AGRI, 'exploitation_sol', 'meshes', 'terre.png'), os.path.join(d, 'meshes', 'terre_pr0.png'))
    shutil.copy(os.path.join(AGRI, 'exploitation_sol', 'meshes', 'herbe.png'), os.path.join(d, 'meshes', 'herbe_pr0.png'))
    decor_pr0.etalonner(os.path.join(d, 'meshes', 'herbe_pr0.png'), 0.68, 0.84, chaleur=0.8)

    def plan(nom, x0, x1, y0, y1, z, rep):
        with open(os.path.join(d, 'meshes', nom), 'w') as o:
            o.write(f'v {x0} {y0} {z}\nv {x1} {y0} {z}\nv {x1} {y1} {z}\nv {x0} {y1} {z}\n'
                    f'vt 0 0\nvt {rep[0]} 0\nvt {rep[0]} {rep[1]}\nvt 0 {rep[1]}\nvn 0 0 1\n'
                    f'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    plan('terre.obj', -1.6, 4.0, -1.0, 2.0, 0.0, (16.8, 9.0))    # 1 motif tous les 33 cm (échelle 1:3)
    plan('herbe.obj', -12, 12, -10, 10, -0.002, (48, 40))
    mat = lambda tex, c: (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.03 0.03 0.03 1</specular><pbr><metal>'
                          f'<albedo_map>model://pr0_sol/meshes/{tex}</albedo_map><roughness>1</roughness><metalness>0</metalness>'
                          f'</metal></pbr></material>')
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?>\n<model><name>pr0_sol</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
    open(os.path.join(d, 'model.sdf'), 'w').write(
        '<?xml version="1.0"?>\n<sdf version="1.9"><model name="pr0_sol"><static>true</static><link name="link">'
        '<collision name="sol"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>'
        '<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
        '<visual name="terre"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://pr0_sol/meshes/terre.obj</uri></mesh>'
        f'</geometry>{mat("terre_pr0.png", "0.95 0.9 0.85")}</visual>'
        '<visual name="herbe"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://pr0_sol/meshes/herbe.obj</uri></mesh>'
        f'</geometry>{mat("herbe_pr0.png", "0.9 0.9 0.86")}</visual></link></model></sdf>\n')


# Parcelle : 9 rangs (3 passes de 3 rangs) de 37 plants (2,4 m), tournières de 0,9 m aux deux bouts
NB_RANGS, NB_PLANTS = 9, 37
FOYERS = [(0.55, 0.0, 0.20), (1.70, 0.30, 0.18), (0.95, 0.85, 0.18), (2.15, 1.00, 0.12)]   # (x, y, rayon) des foyers


def parcelle(cran, infos, graine=2027):
    rnd = random.Random(graine)
    c = CRANS[cran]
    plants = []
    for r in range(NB_RANGS):
        y = (r - 1) * INTER_RANG
        for i in range(NB_PLANTS):
            x = i * PAS
            # probabilité d'infection : décroît avec la distance au foyer le plus proche + quelques cas isolés
            d = min(math.hypot(x - fx, y - fy) / fr for fx, fy, fr in FOYERS)
            p_mal = 0.95 * math.exp(-d * d) + 0.012
            t = rnd.random()
            etat = 'malade' if t < p_mal * 0.65 else 'debut' if t < p_mal else 'saine'
            plants.append(dict(id=f'r{r}_p{i:02d}', rang=r, rang_y=round(y, 4), x=round(x, 4), y=round(y, 4), etat=etat,
                               variante=rnd.choice('ab'), lacet=round(rnd.uniform(0, 2 * math.pi), 3),
                               h=round(c['h_plante'] * rnd.uniform(0.90, 1.0), 4)))
    L = [f'''<?xml version="1.0"?>
<sdf version="1.9">
  <!-- Piste de démonstration PR0 à l'échelle 1:3 (cran {cran}, plantes <= {c["h_plante"] * 1000:.0f} mm) :
       {NB_RANGS} rangs à {INTER_RANG * 1000:.0f} mm, {NB_PLANTS} plants par rang au pas de {PAS * 1000:.1f} mm, 3 passes de 3 rangs.
       Généré par outils/generer.py : ne pas éditer à la main. -->
  <world name="parcelle_pr0">
    <physics name="pas_2ms" type="dart"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <gravity>0 0 -9.81</gravity>
    <!-- Éclairage : soleil de fin de matinée (45°) chaud et franc, ombres longues ; ciel bleu en lumière d'appoint froide
         venant de l'opposé ; ambiante faible pour garder le modelé. Ciel : cubemap outils/ciel.py (sert aussi aux reflets). -->
    <scene><ambient>0.34 0.36 0.40 1</ambient><background>0.62 0.74 0.88 1</background><shadows>true</shadows><grid>false</grid>
      <sky><cubemap_uri>model://pr0_ciel/ciel.dds</cubemap_uri></sky></scene>
    <light type="directional" name="soleil">
      <cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>1.0 0.93 0.80 1</diffuse>
      <specular>0.45 0.42 0.38 1</specular><direction>-0.50 0.50 -0.70</direction><intensity>1.35</intensity>
    </light>
    <light type="directional" name="ciel">
      <cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.36 0.44 0.58 1</diffuse>
      <specular>0 0 0 1</specular><direction>0.45 -0.35 -0.82</direction><intensity>0.7</intensity>
    </light>
    <light type="directional" name="contre_jour">
      <cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.30 0.28 0.24 1</diffuse>
      <specular>0.15 0.14 0.12 1</specular><direction>0.6 0.7 -0.35</direction><intensity>0.6</intensity>
    </light>
    <include><uri>model://pr0_sol</uri><name>sol</name><pose>0 0 0 0 0 0</pose></include>''', decor_pr0.INCLUDES]
    # bordures en bois de la mini-parcelle factice
    x0, x1, y0, y1 = -1.45, 3.85, -0.62, 1.52
    for n, (cx, cy, lx, ly) in {'nord': ((x0 + x1) / 2, y1, x1 - x0, 0.03), 'sud': ((x0 + x1) / 2, y0, x1 - x0, 0.03),
                                'ouest': (x0, (y0 + y1) / 2, 0.03, y1 - y0), 'est': (x1, (y0 + y1) / 2, 0.03, y1 - y0)}.items():
        L.append(f'    <model name="bordure_{n}"><static>true</static><pose>{cx:.3f} {cy:.3f} 0.04 0 0 0</pose><link name="l">'
                 f'<visual name="v"><geometry><box><size>{lx:.3f} {ly:.3f} 0.08</size></box></geometry><material>'
                 f'<ambient>0.45 0.32 0.2 1</ambient><diffuse>0.45 0.32 0.2 1</diffuse></material></visual>'
                 f'<collision name="c"><geometry><box><size>{lx:.3f} {ly:.3f} 0.08</size></box></geometry></collision></link></model>')
    # piquets de début de rang (repères visuels des 3 passes)
    for k, yb in enumerate((0.0, 0.45, 0.9)):
        for xb in (-0.25, 2.65):
            L.append(f'    <model name="piquet_{k}_{"a" if xb < 0 else "b"}"><static>true</static><pose>{xb} {yb + 0.225:.3f} 0.09 0 0 0</pose>'
                     f'<link name="l"><visual name="v"><geometry><cylinder><radius>0.008</radius><length>0.18</length></cylinder>'
                     f'</geometry><material><ambient>0.9 0.45 0.1 1</ambient><diffuse>0.9 0.45 0.1 1</diffuse></material></visual></link></model>')
    for p in plants:
        info = infos[f'{p["etat"]}_{p["variante"]}']
        s_xy = DIAMETRE_ROSETTE / info['largeur'] * random.Random(p['id']).uniform(0.92, 1.05)
        s_z = p['h'] / info['hauteur']
        # le centre de la rosette doit tomber pile sur la position de semis
        cx, cy = info['centre']
        ca, sa = math.cos(p['lacet']), math.sin(p['lacet'])
        ox, oy = -(ca * cx - sa * cy) * s_xy, -(sa * cx + ca * cy) * s_xy
        nom = p['id']
        L.append(f'    <model name="{nom}"><static>true</static><pose>{p["x"] + ox:.4f} {p["y"] + oy:.4f} 0 0 0 {p["lacet"]}</pose>'
                 f'<link name="l"><visual name="v"><geometry><mesh><uri>model://pr0_betterave_{p["etat"]}_{p["variante"]}/meshes/plant.obj</uri>'
                 f'<scale>{s_xy:.4f} {s_xy:.4f} {s_z:.4f}</scale></mesh></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
                 f'<specular>0.05 0.05 0.05 1</specular><pbr><metal><albedo_map>model://pr0_betterave_{p["etat"]}_{p["variante"]}/meshes/'
                 f'{info["texture"]}</albedo_map><roughness>0.95</roughness><metalness>0</metalness></metal></pbr></material></visual></link></model>')
    L.append('  </world>\n</sdf>\n')
    verite = dict(cran=cran, h_plante=c['h_plante'], inter_rang=INTER_RANG, pas=PAS, nb_rangs=NB_RANGS, nb_plants_rang=NB_PLANTS,
                  plants=plants)
    return '\n'.join(L), verite


def main():
    infos = modeles_plants()
    modeles_outils()
    sol()
    decor_pr0.generer(PKG, AGRI)
    for cran in CRANS:
        modele = f'pr0_{cran}'
        d = os.path.join(PKG, 'models', modele)
        if os.path.isdir(d):
            shutil.rmtree(d)
        shutil.copytree(os.path.join(MAILLAGES, f'mesh_{cran}'), os.path.join(d, 'meshes'),
                        ignore=shutil.ignore_patterns('*.json'))
        open(os.path.join(d, 'model.config'), 'w').write(
            f'<?xml version="1.0"?>\n<model><name>{modele}</name><version>3.0</version><sdf version="1.9">model.sdf</sdf>'
            f'<description>PR0 (Prototype 0) Rév. C silhouette MK1, cran {cran} : rover agricole 3x3 à l\'échelle 1:3 '
            f'(Ackermann + pivot ±60°, portique CoreXY 340 x 180 mm, caméra SC0874 Wide)</description></model>\n')
        open(os.path.join(d, 'model.sdf'), 'w').write(modele_sdf(cran))
        os.makedirs(os.path.join(PKG, 'urdf'), exist_ok=True)
        open(os.path.join(PKG, 'urdf', f'pr0_{cran}.urdf'), 'w').write(urdf(cran))
        monde, verite = parcelle(cran, infos)
        os.makedirs(os.path.join(PKG, 'worlds'), exist_ok=True)
        open(os.path.join(PKG, 'worlds', f'parcelle_pr0_{cran}.sdf'), 'w').write(monde)
        json.dump(verite, open(os.path.join(PKG, 'worlds', f'verite_terrain_{cran}.json'), 'w'), indent=1)
        n = {e: sum(1 for p in verite['plants'] if p['etat'] == e) for e in ('saine', 'debut', 'malade')}
        print(f'{cran} : modèle, URDF et parcelle générés — {len(verite["plants"])} plants {n}')


if __name__ == '__main__':
    main()
