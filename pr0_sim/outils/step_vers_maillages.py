#!/usr/bin/env python3
"""Convertit l'export STEP SolidWorks du PR0 en maillages colorés par lien URDF.

Chaque pièce de l'assemblage est triangulée à sa position réelle, rattachée au lien
URDF de son sous-assemblage (SA02 -> wheel_left_link, ...), ramenée dans le repère de
ce lien (origines de pr0.urdf, configuration T3_HAUT_230) puis regroupée par couleur
SolidWorks. Sortie : un STL binaire par (lien, couleur) + un fichier JSON décrivant
les visuels (couleur, transparence).

Usage : step_vers_maillages.py PR0_T3_230.STEP dossier_sortie [--lister] [--T1]
"""
import json
import os
import struct
import sys
from collections import defaultdict

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType, XCAFDoc_ShapeTool
from OCP.TDF import TDF_Label
from OCP.OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.gp import gp_Vec

# Sous-assemblage -> (lien URDF, origine du lien dans le repère robot en mm, config T3)
LIENS = {
    "SA02_Roue_Motrice_G": ("wheel_left_link", (-175.0, 225.0, 60.0)),
    "SA03_Roue_Motrice_D": ("wheel_right_link", (-175.0, -225.0, 60.0)),
    "SA04_Fourche_Directrice_G": ("steer_fork_left_link", (175.0, 225.0, 136.0)),
    "SA05_Roue_Directrice_G": ("wheel_front_left_link", (175.0, 225.0, 60.0)),
    "SA06_Fourche_Directrice_D": ("steer_fork_right_link", (175.0, -225.0, 136.0)),
    "SA07_Roue_Directrice_D": ("wheel_front_right_link", (175.0, -225.0, 60.0)),
    "SA08_Traverse_Mobile_X": ("gantry_bridge_link", (0.0, 0.0, 350.0)),
    "SA09_Chariot_Buse_Y": ("nozzle_carriage_link", (0.0, 0.0, 350.0)),
}


def nom(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return "?"


def couleur(ctool, *formes):
    """Couleur sRGB (comme dans SolidWorks) portée par une forme, ou None."""
    c = Quantity_Color()
    for obj in formes:
        if obj is None:
            continue
        if isinstance(obj, TDF_Label):
            obj = XCAFDoc_ShapeTool.GetShape_s(obj)
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            try:
                if ctool.GetColor(obj, t, c):
                    r, g, b = (Quantity_Color.Convert_LinearRGB_To_sRGB_s(v) for v in (c.Red(), c.Green(), c.Blue()))
                    return (round(r, 3), round(g, 3), round(b, 3))
            except Exception:
                pass
    return None


def piece_alpha(n):
    """Transparence : cuve HDPE translucide et eau visibles comme sur le rendu CAO."""
    if n.startswith("PR0_Cuve_055L"):
        return 0.35
    if n.startswith("PR0_Eau_055L"):
        return 0.75
    return 1.0


# Apparence physique (rendu PBR) par famille de pièces : (couleur imposée ou None, métal, rugosité).
# Les enveloppes « stock » exportées en blanc par SolidWorks reçoivent la teinte de la pièce réelle.
APPARENCES = [
    ("PR0_Profile_", None, 0.85, 0.32),                       # alu 6063 anodisé
    ("tige_D10", (0.86, 0.87, 0.90), 1.0, 0.12),              # tiges acier chromé
    ("PR0_Tige_D10", (0.86, 0.87, 0.90), 1.0, 0.12),
    ("LM10LUU", (0.74, 0.76, 0.79), 1.0, 0.28),               # douilles à billes
    ("PR0_Roulement_608ZZ", (0.74, 0.76, 0.79), 1.0, 0.25),
    ("moteur_MT1702", (0.09, 0.09, 0.10), 0.35, 0.45),        # NEMA 17 noir
    ("Buse_terminale", (0.85, 0.66, 0.33), 1.0, 0.28),        # buse laiton
    ("PR0_Moteur_JGY370", None, 0.75, 0.35),
    ("PR0_Roue_Motrice", None, 0.0, 0.92),                    # bande caoutchouc
    ("PR0_Cuve_055L", None, 0.0, 0.08),
    ("PR0_Eau_055L", None, 0.0, 0.05),
    ("PR0_Batterie", None, 0.1, 0.6),
    ("PR0_Camera", None, 0.2, 0.45),
    ("PR0_Servo", None, 0.0, 0.4),
]


def apparence(n, rgb):
    for prefixe, c, metal, rugo in APPARENCES:
        if n.startswith(prefixe):
            return (c or rgb), metal, rugo
    return rgb, 0.0, 0.55                                     # PETG imprimé : plastique satiné


def main():
    step, sortie = sys.argv[1], sys.argv[2]
    if "--T1" in sys.argv:          # cran bas : portique et chariot 60 mm plus bas
        for sa in ("SA08_Traverse_Mobile_X", "SA09_Chariot_Buse_Y"):
            LIENS[sa] = (LIENS[sa][0], (0.0, 0.0, 290.0))
    lister = "--lister" in sys.argv
    doc = TDocStd_Document(TCollection_ExtendedString("pr0"))
    lecteur = STEPCAFControl_Reader()
    lecteur.SetColorMode(True)
    lecteur.SetNameMode(True)
    if lecteur.ReadFile(step) != IFSelect_RetDone:
        sys.exit("lecture STEP impossible")
    lecteur.Transfer(doc)
    stool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ctool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    # (lien, rgb) -> liste de triangles (en mm, repère du lien)
    paquets = defaultdict(list)
    pieces = []

    def parcourir(label, loc, chemin, coul_parent):
        n = nom(label)
        coul_ici = couleur(ctool, label) or coul_parent
        if stool.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            stool.GetComponents_s(label, comps)
            for i in range(1, comps.Length() + 1):
                comp = comps.Value(i)
                ref = TDF_Label()
                stool.GetReferredShape_s(comp, ref)
                sous_loc = loc.Multiplied(stool.GetLocation_s(comp))
                coul_comp = couleur(ctool, comp) or coul_ici
                parcourir(ref, sous_loc, chemin + [n], coul_comp)
            return
        forme = stool.GetShape_s(label)
        tr_global = loc.Transformation()
        lien, origine = "base_link", (0.0, 0.0, 0.0)
        for sa, (l, o) in LIENS.items():
            if sa in chemin:
                lien, origine = l, o
        BRepMesh_IncrementalMesh(forme, 0.25, False, 0.35, True)
        exp = TopExp_Explorer(forme, TopAbs_FACE)
        ntri = 0
        bb = [[1e9] * 3, [-1e9] * 3]
        while exp.More():
            face = TopoDS.Face(exp.Current())
            # couleur de face si définie, sinon pièce
            rgb = couleur(ctool, face) or coul_ici or (0.7, 0.7, 0.7)
            c_app, metal, rugo = apparence(n, rgb)
            cle = (lien, tuple(c_app), piece_alpha(n), metal, rugo)
            l = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, l)
            if tri is not None:
                tr = tr_global.Multiplied(l.Transformation())
                inv = face.Orientation() == TopAbs_REVERSED
                # normales lisses par sommet (rendu des cylindres : roues, tiges, moteurs)
                if not tri.HasNormals():
                    BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
                pts, nrm = [], []
                for i in range(1, tri.NbNodes() + 1):
                    p = tri.Node(i).Transformed(tr)
                    pts.append((p.X() - origine[0], p.Y() - origine[1], p.Z() - origine[2]))
                    d = tri.Normal(i)
                    d = gp_Vec(d.X(), d.Y(), d.Z()).Transformed(tr)
                    s = -1.0 if inv else 1.0
                    nrm.append((s * d.X(), s * d.Y(), s * d.Z()))
                    for k in range(3):
                        bb[0][k] = min(bb[0][k], p.Coord(k + 1))
                        bb[1][k] = max(bb[1][k], p.Coord(k + 1))
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get()
                    if inv:
                        b, c = c, b
                    paquets[cle].append(((pts[a - 1], pts[b - 1], pts[c - 1]), (nrm[a - 1], nrm[b - 1], nrm[c - 1])))
                    ntri += 1
            exp.Next()
        pieces.append((lien, "/".join(chemin[1:] + [n]), coul_ici, ntri, bb))

    libres = TDF_LabelSequence()
    stool.GetFreeShapes(libres)
    for i in range(1, libres.Length() + 1):
        parcourir(libres.Value(i), TopLoc_Location(), [], None)

    if lister:
        for lien, chemin, c, ntri, bb in sorted(pieces):
            print(f"{lien:24s} {chemin:70s} rgb={c} tri={ntri} "
                  f"min={[round(x) for x in bb[0]]} max={[round(x) for x in bb[1]]}")

    os.makedirs(sortie, exist_ok=True)
    visuels = defaultdict(list)
    compte = defaultdict(int)
    for (lien, rgb, alpha, metal, rugo), tris in sorted(paquets.items()):
        k = compte[lien]
        compte[lien] += 1
        fichier = f"{lien}_{k}.obj"
        # OBJ en mètres avec normales lisses (le STL n'a que des normales de facettes)
        with open(os.path.join(sortie, fichier), "w") as f:
            f.write(f"# PR0 {lien} : maillage issu du STEP SolidWorks (m)\n")
            for pts, _ in tris:
                for p in pts:
                    f.write(f"v {p[0] / 1000:.6f} {p[1] / 1000:.6f} {p[2] / 1000:.6f}\n")
            for _, ns in tris:
                for q in ns:
                    m = (q[0] ** 2 + q[1] ** 2 + q[2] ** 2) ** 0.5 or 1.0
                    f.write(f"vn {q[0] / m:.4f} {q[1] / m:.4f} {q[2] / m:.4f}\n")
            for i in range(len(tris)):
                a = 3 * i + 1
                f.write(f"f {a}//{a} {a + 1}//{a + 1} {a + 2}//{a + 2}\n")
        visuels[lien].append({"fichier": fichier, "rgb": [round(x, 3) for x in rgb], "alpha": alpha, "metal": metal,
                              "rugosite": rugo, "triangles": len(tris)})
    with open(os.path.join(sortie, "visuels.json"), "w") as f:
        json.dump(visuels, f, indent=1)
    for lien, v in visuels.items():
        print(lien, [(x["fichier"], x["rgb"], x["triangles"]) for x in v])


if __name__ == "__main__":
    main()
