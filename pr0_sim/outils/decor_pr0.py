"""Décor de la piste PR0 : cour de ferme (modèles du projet Vigie), station de recharge, panneau de la piste."""
import os
import shutil

import cv2
import numpy as np

DECOR_AGRI = ['hangar', 'haie', 'arbre_0', 'arbre_1']

INCLUDES = '''    <include><uri>model://pr0_station</uri><name>station</name><pose>-0.62 0 0 0 0 0</pose></include>
    <include><uri>model://pr0_panneau</uri><name>panneau</name><pose>-1.78 0.95 0 0 0 -0.1</pose></include>
    <include><uri>model://hangar</uri><name>hangar</name><pose>-5.2 0.45 0 0 0 1.5708</pose></include>
    <include><uri>model://haie</uri><name>haie_nord</name><pose>0.5 4.2 0 0 0 0</pose></include>
    <include><uri>model://haie</uri><name>haie_est</name><pose>8.8 0.0 0 0 0 1.5708</pose></include>
    <include><uri>model://arbre_0</uri><name>arbre_0</name><pose>5.8 5.6 0 0 0 0.8</pose></include>
    <include><uri>model://arbre_1</uri><name>arbre_1</name><pose>-2.6 6.2 0 0 0 2.1</pose></include>
    <include><uri>model://arbre_0</uri><name>arbre_2</name><pose>11.5 -3.0 0 0 0 4.0</pose></include>
    <include><uri>model://arbre_1</uri><name>arbre_3</name><pose>-9.5 4.5 0 0 0 0.4</pose></include>
    <include><uri>model://arbre_0</uri><name>arbre_4</name><pose>12.0 6.5 0 0 0 1.9</pose></include>'''


def ecrire_modele(pkg, nom, corps):
    d = os.path.join(pkg, 'models', nom)
    os.makedirs(os.path.join(d, 'meshes'), exist_ok=True)
    with open(os.path.join(d, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{nom}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
    with open(os.path.join(d, 'model.sdf'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<sdf version="1.9"><model name="{nom}"><static>true</static><link name="l">\n'
                f'{corps}\n</link></model></sdf>\n')
    return d


def mat(rgb, metal=0.0, rugo=0.8, emissif=None):
    r, g, b = rgb
    em = f'<emissive>{emissif[0]} {emissif[1]} {emissif[2]} 1</emissive>' if emissif else ''
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>{em}'
            f'<pbr><metal><metalness>{metal}</metalness><roughness>{rugo}</roughness></metal></pbr></material>')


def boite(nom, pose, taille, m, collision=False):
    g = f'<geometry><box><size>{taille}</size></box></geometry>'
    c = f'<collision name="{nom}"><pose>{pose}</pose>{g}</collision>' if collision else ''
    return f'<visual name="{nom}"><pose>{pose}</pose>{g}{m}</visual>{c}'


def panneau(pkg):
    d = ecrire_modele(pkg, 'pr0_panneau', '')
    W, H = 1200, 600
    im = np.full((H, W, 3), (34, 48, 28), np.uint8)
    cv2.rectangle(im, (18, 18), (W - 18, H - 18), (120, 175, 140), 6)
    cv2.rectangle(im, (18, 18), (W - 18, 150), (52, 98, 30), -1)
    f = cv2.FONT_HERSHEY_DUPLEX

    def texte(t, y, e, c=(235, 245, 238), ep=2):
        (tw, _), _ = cv2.getTextSize(t, f, e, ep)
        cv2.putText(im, t, ((W - tw) // 2, y), f, e, c, ep, cv2.LINE_AA)
    texte('PR0  -  PROTOTYPE 0', 112, 2.6, (255, 255, 255), 5)
    texte('Rover agricole 3 x 3  -  Rev. C', 235, 1.5, (190, 230, 200), 3)
    texte("Piste de demonstration a l'echelle 1:3", 320, 1.25)
    texte('9 rangs a 150 mm  -  333 betteraves  -  pas 67 mm', 395, 1.05, (200, 215, 205))
    texte('Detection et traitement localise de la cercosporiose', 470, 1.0, (200, 215, 205))
    texte('Ackermann + pivot 60 deg  -  CoreXY 340 x 180 mm  -  SC0874', 540, 0.9, (150, 190, 165))
    cv2.imwrite(os.path.join(d, 'meshes', 'panneau_pr0.png'), im)
    with open(os.path.join(d, 'meshes', 'face.obj'), 'w') as o:
        o.write('v -0.4 0 0\nv 0.4 0 0\nv 0.4 0 0.4\nv -0.4 0 0.4\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 -1 0\n'
                'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    bois = mat((0.42, 0.3, 0.19), 0, 0.9)
    corps = (boite('pied_g', '-0.36 0.014 0.35 0 0 0', '0.03 0.03 0.7', bois)
             + boite('pied_d', '0.36 0.014 0.35 0 0 0', '0.03 0.03 0.7', bois)
             + boite('planche', '0 0.014 0.68 0 0 0', '0.84 0.02 0.44', bois)
             + '<visual name="face"><pose>0 0.003 0.48 0 0 0</pose><geometry><mesh><uri>model://pr0_panneau/meshes/face.obj'
               '</uri></mesh></geometry><material><ambient>0.8 0.8 0.8 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><emissive>0.08 0.08 0.08 1'
               '</emissive><pbr><metal><albedo_map>model://pr0_panneau/meshes/panneau_pr0.png</albedo_map><roughness>1.0</roughness>'
               '</metal></pbr></material></visual>')
    ecrire_modele(pkg, 'pr0_panneau', corps)


def station(pkg):
    beton = mat((0.42, 0.42, 0.4), 0, 0.95)
    gris = mat((0.18, 0.2, 0.22), 0.6, 0.35)
    jaune = mat((0.95, 0.75, 0.1), 0, 0.6)
    led = mat((0.2, 1, 0.45), 0, 0.3, (0.1, 0.9, 0.35))
    cuivre = mat((0.85, 0.5, 0.3), 1, 0.3)
    c = boite('dalle', '0 0 0.003 0 0 0', '0.95 0.8 0.006', beton)
    for i in range(5):
        for s in (-1, 1):
            c += boite(f'bande{i}_{s}', f'{-0.3 + 0.15 * i:.2f} {s * 0.37:.2f} 0.0062 0 0 0', '0.07 0.03 0.002', jaune)
    c += boite('borne', '-0.56 0 0.22 0 0 0', '0.12 0.22 0.44', gris)
    c += boite('toit', '-0.54 0 0.45 0 0 0', '0.2 0.3 0.02', gris)
    c += boite('ecran', '-0.498 0 0.33 0 0 0', '0.004 0.13 0.07', led)
    c += boite('contact_g', '-0.47 0.06 0.1 0 0 0', '0.06 0.03 0.02', cuivre)
    c += boite('contact_d', '-0.47 -0.06 0.1 0 0 0', '0.06 0.03 0.02', cuivre)
    ecrire_modele(pkg, 'pr0_station', c)


def etalonner(png, saturation, luminosite, chaleur=0.0):
    """Étalonnage d'une texture végétale (copie locale) : vert moins saturé et moins clair, légèrement réchauffé.
    Les textures d'origine sont très saturées : à l'écran, cela donne l'aspect « jeu vidéo » d'un vert plastique."""
    import cv2
    import numpy as np
    im = cv2.imread(png, cv2.IMREAD_UNCHANGED)
    if im is None:
        return
    bgr = im[..., :3]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[..., 1] *= saturation
    hsv[..., 2] *= luminosite
    hsv[..., 0] = np.clip(hsv[..., 0] - 4 * chaleur, 0, 179)          # teinte : vert -> vert olive
    bgr = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)
    if im.shape[2] == 4:
        bgr = np.dstack([bgr, im[..., 3]])
    cv2.imwrite(png, bgr)


def generer(pkg, agri):
    for m in DECOR_AGRI:
        d = os.path.join(pkg, 'models', m)
        if os.path.isdir(d):
            shutil.rmtree(d)
        shutil.copytree(os.path.join(agri, m), d)
        for png in ('feuillage.png',):
            f = os.path.join(d, 'meshes', png)
            if os.path.isfile(f):
                etalonner(f, 0.72, 0.86, chaleur=0.6)
    panneau(pkg)
    station(pkg)
