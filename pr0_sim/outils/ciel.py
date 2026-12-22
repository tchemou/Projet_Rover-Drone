#!/usr/bin/env python3
"""Ciel de la simulation PR0 : cubemap DDS (6 faces RGBA8) pour <sky><cubemap_uri> de Gazebo (ogre2).

Dégradé zénith bleu profond -> horizon laiteux, halo du soleil dans la direction de la lumière « soleil » du monde,
couche de cumulus doux (bruit fractal projeté sur un plan horizontal), sol neutre sous l'horizon.
Le même ciel sert de carte d'environnement : les pièces métalliques du rover y prennent leurs reflets.

    python3 outils/ciel.py            -> models/pr0_ciel/ciel.dds
"""
import os
import struct

import numpy as np

N = 512                                            # côté d'une face (pixels)
SOLEIL = np.array([0.50, -0.50, 0.70])             # vers le soleil (repère monde Z haut) = -direction de la lumière
SOLEIL /= np.linalg.norm(SOLEIL)


def bruit_valeur(gx, gy, grille):
    """Bruit de valeur périodique, interpolation lissée (continu entre les faces : il ne dépend que de (gx, gy))."""
    n = grille.shape[0]
    x0, y0 = np.floor(gx).astype(int), np.floor(gy).astype(int)
    fx, fy = gx - x0, gy - y0
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
    g = lambda i, j: grille[(j) % n, (i) % n]
    a, b = g(x0, y0), g(x0 + 1, y0)
    c, d = g(x0, y0 + 1), g(x0 + 1, y0 + 1)
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy


def fbm(px, py, grille, octaves=6):
    s, amp, f, tot = 0.0, 0.5, 1.0, 0.0
    for k in range(octaves):
        s = s + amp * bruit_valeur(px * f + 17.3 * k, py * f - 9.1 * k, grille)
        tot += amp
        amp *= 0.5
        f *= 2.03
    return s / tot


def couleur(d, grille):
    """d : directions (…, 3) normalisées, repère monde Z haut -> RGB linéaire 0..1."""
    z = d[..., 2]
    h = np.clip(z, 0, 1)
    zenith = np.array([0.17, 0.36, 0.70])
    horizon = np.array([0.74, 0.82, 0.90])
    t = (1 - h) ** 3.2
    ciel = zenith * (1 - t[..., None]) + horizon * t[..., None]
    # halo et disque du soleil
    cs = np.clip((d * SOLEIL).sum(-1), -1, 1)
    halo = 0.22 * np.exp((cs - 1) * 9) + 0.5 * np.exp((cs - 1) * 120)
    disque = (cs > 0.99965).astype(float)
    ciel = ciel + (halo + 3 * disque)[..., None] * np.array([1.0, 0.92, 0.78])
    # cumulus : plan horizontal à l'altitude 1, vus d'en dessous
    k = 1.0 / np.maximum(z, 0.04)
    px, py = d[..., 0] * k * 2.2, d[..., 1] * k * 2.2
    n = fbm(px, py, grille)
    couv = np.clip((n - 0.52) / 0.16, 0, 1) ** 1.4
    couv *= np.clip((z - 0.03) / 0.32, 0, 1)                           # s'efface vers l'horizon (brume)
    eclaire = 0.82 + 0.18 * np.clip(fbm(px + 0.07, py + 0.07, grille) - n + 0.5, 0, 1)
    nuage = np.array([0.97, 0.97, 0.98]) * eclaire[..., None]
    ciel = ciel * (1 - couv[..., None]) + nuage * couv[..., None]
    # sous l'horizon : sol neutre (invisible derrière le décor, mais utile aux reflets)
    sol = np.array([0.33, 0.36, 0.30])
    b = np.clip(-z * 6, 0, 1)[..., None]
    return np.clip(ciel * (1 - b) + sol * b, 0, 1)


def faces():
    """Faces DDS dans l'ordre +X, -X, +Y, -Y, +Z, -Z (convention cubemap, Y haut) ;
    le monde Gazebo est Z haut : on passe du repère cubemap (x, y, z) au monde (x, -z, y)."""
    c = (np.arange(N) + 0.5) / N * 2 - 1
    u, v = np.meshgrid(c, c)                     # u vers la droite, v vers le bas
    un = np.ones_like(u)
    dirs = [np.stack([un, -v, -u], -1), np.stack([-un, -v, u], -1), np.stack([u, un, v], -1),
            np.stack([u, -un, -v], -1), np.stack([u, -v, un], -1), np.stack([-u, -v, -un], -1)]
    rng = np.random.default_rng(7)
    grille = rng.random((256, 256))
    out = []
    for d in dirs:
        d = d / np.linalg.norm(d, axis=-1, keepdims=True)
        monde = np.stack([d[..., 0], -d[..., 2], d[..., 1]], -1)
        rgb = couleur(monde, grille) ** (1 / 2.2)                       # sRGB approché
        bgra = np.dstack([rgb[..., 2], rgb[..., 1], rgb[..., 0], np.ones_like(rgb[..., 0])])
        out.append((bgra * 255 + 0.5).astype(np.uint8))
    return out


def ecrire_dds(chemin, faces_):
    en_tete = struct.pack('<4s7I44x', b'DDS ', 124, 0x1 | 0x2 | 0x4 | 0x8 | 0x1000, N, N, N * 4, 0, 0)
    pf = struct.pack('<2I4s5I', 32, 0x41, b'\0\0\0\0', 32, 0x00FF0000, 0x0000FF00, 0x000000FF, 0xFF000000)
    caps = struct.pack('<4I4x', 0x1000 | 0x8, 0x200 | 0xFC00, 0, 0)
    with open(chemin, 'wb') as f:
        f.write(en_tete + pf + caps)
        for fa in faces_:
            f.write(fa.tobytes())


if __name__ == '__main__':
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'pr0_ciel')
    os.makedirs(d, exist_ok=True)
    fs = faces()
    ecrire_dds(os.path.join(d, 'ciel.dds'), fs)
    with open(os.path.join(d, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model><name>pr0_ciel</name><version>1.0</version><sdf version="1.9">'
                'model.sdf</sdf><description>Ciel (cubemap) de la simulation PR0, généré par outils/ciel.py</description></model>\n')
    with open(os.path.join(d, 'model.sdf'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<sdf version="1.9"><model name="pr0_ciel"><static>true</static><link name="l"/></model></sdf>\n')
    try:
        import cv2
        croix = np.zeros((N * 3, N * 4, 4), np.uint8)
        for (r, c), fa in zip([(1, 2), (1, 0), (0, 1), (2, 1), (1, 1), (1, 3)], fs):
            croix[r * N:(r + 1) * N, c * N:(c + 1) * N] = fa
        cv2.imwrite(os.path.join(d, 'apercu_croix.png'), croix[..., :3])
    except ImportError:
        pass
    print('ciel écrit :', os.path.join(d, 'ciel.dds'))
