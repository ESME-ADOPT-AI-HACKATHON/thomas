"""Objets médicaux du plateau, modélisés en primitives MuJoCo.

Ce script vit dans ~/tars_med_ws/objets (dépôt "thomas"). Il travaille dans
~/tars_med_ws/scene (variable SCENE), qui contient une COPIE des fichiers de scène
de PC-simu (voir scene/SOURCE_PC-SIMU.txt) : le dépôt PC-simu n'est jamais touché.
Il génère dans scene/ :
    objets_medicaux.xml    les 9 corps libres : les objets modélisés ci-dessous,
                           les cylindres de test d'objets.xml pour les autres cases
    g1_tars_medical.xml    copie de g1_tars.xml : keyframe des objets recalée
                           + triangles des sangles (scene/sangles.py)
    scene_medicale.xml     copie de scene_tars.xml qui inclut les deux fichiers ci-dessus

Lancer :
    python3 ~/tars_med_ws/objets/objets_medicaux.py
    python3 ~/tars_med_ws/objets/voir_objets.py      # vérification sans le robot

Ajouter un objet : une entrée dans OBJETS_MED, avec la même clé que le nom de la
case dans cases.json. Repère de l'objet : x = profondeur du plateau (vers l'avant
du robot), y = gauche du robot, z = haut ; origine au-dessus du centre de la case.
"""
import math
import os
import pathlib
import re
import sys

import numpy as np

# Dossier de scène (copie de PC-simu dans le dépôt thomas) : on y lit et on y écrit les XML.
ICI = pathlib.Path(os.environ.get("SCENE", os.path.expanduser("~/tars_med_ws/scene")))
sys.path.insert(0, str(ICI))
import sangles                                     # triangles des sangles (scene/sangles.py)
CONTACT = 'condim="4" friction="1.0 0.02 0.001"'   # = config.CONTACT_OBJET

PLASTIQUE = "0.92 0.94 0.96 0.85"
PISTON = "0.55 0.75 0.95 1"
EMBOUT = "0.95 0.95 0.95 1"


def cyl_x(x0, x1, d):
    """Cylindre couché selon x, de x0 à x1, diamètre d."""
    return dict(type="cylinder", fromto=(x0, 0, 0, x1, 0, 0), r=d / 2)


# ---------------------------------------------------------------------------
# Seringue, case 1, posée à plat. Cotes du plan fourni (2 déc. 2026), en m :
#   poussoir  Ø20 x 16    collerette 36 x 2 (épaisseur)    corps Ø22 x 94
#   embout    Ø10 x 36    longueur totale 148
# Hypothèse : la collerette fait 22 mm dans le 3e sens (= Ø du corps), pour que
# la seringue repose à plat sur le corps ET la collerette sans rouler.
# Couchée selon x (axe long de la case, 185 mm), poussoir côté robot (-x).
# ---------------------------------------------------------------------------
L_POUSSOIR, L_COLL, L_CORPS, L_EMBOUT = 0.016, 0.002, 0.094, 0.036
_L = L_POUSSOIR + L_COLL + L_CORPS + L_EMBOUT      # 0.148
_x = -_L / 2                                       # bout du poussoir
_x1 = _x + L_POUSSOIR
_x2 = _x1 + L_COLL
_x3 = _x2 + L_CORPS

SERINGUE = dict(
    masse=0.015,                 # kg, seringue vide de cette taille
    z_axe=0.011,                 # hauteur de l'origine (axe) au-dessus du fond
    pieces=[
        dict(nom="poussoir", rgba=PISTON, **cyl_x(_x, _x1, 0.020)),
        dict(nom="collerette", rgba=PLASTIQUE, type="box",
             pos=((_x1 + _x2) / 2, 0, 0), size=(L_COLL / 2, 0.018, 0.011)),
        dict(nom="corps", rgba=PLASTIQUE, **cyl_x(_x2, _x3, 0.022)),
        dict(nom="embout", rgba=EMBOUT, **cyl_x(_x3, _x3 + L_EMBOUT, 0.010)),
    ],
    # zone de prise : milieu du corps, mors fermant selon y, 22 mm
    prise=dict(pos=((_x2 + _x3) / 2, 0, 0), largeur=0.022, axe_fermeture="y"),
)

# ---------------------------------------------------------------------------
# Compresse de gaze, case 2 ("gaz"). Objet MOU : cotes mesurées déjà pincée à la
# main, Ø30 x 70 mm. Modélisée rigide -> NE PAS serrer au-delà de 30 mm
# (serrage_max = 0) et force faible.
# Posée couchée sur sa face cylindrique.
# DÉPLACÉE (demande utilisateur 2026-12-03) dans la case 6 = case centrale, juste derrière
# le rouleau et à côté de la boîte Micropore ; la case 2 est vide. Le corps garde le nom
# "gaz". Case 6 = 59 (y) x 100 (x) mm : la longueur (70) ne tient que selon x ->
# orientation trouvée par placer_dans_case() (axe selon la profondeur, x).
# ---------------------------------------------------------------------------
COMPRESSE = dict(
    case=6,                      # case du plateau (sinon : la case qui porte le nom du corps)
    placement="auto",
    masse=0.010,                 # kg, rouleau de gaze
    z_axe=0.015,
    # gaze molle : s'écrase au contact et ne roule pas -> frottement de roulement fort
    contact='condim="6" friction="1.0 0.02 0.02"',
    pieces=[dict(nom="rouleau", rgba="0.97 0.97 0.93 1", type="cylinder",
                 fromto=(0, -0.035, 0, 0, 0.035, 0), r=0.015),
            # 2 traits bleus près des extrémités, comme sur une vraie compresse :
            # décoratifs (aucune collision, aucune masse), à 8 mm des bouts, 2 mm de large
            dict(nom="trait_1", rgba="0.15 0.35 0.85 1", type="cylinder", visuel=True,
                 fromto=(0, -0.028, 0, 0, -0.026, 0), r=0.0152),
            dict(nom="trait_2", rgba="0.15 0.35 0.85 1", type="cylinder", visuel=True,
                 fromto=(0, 0.026, 0, 0, 0.028, 0), r=0.0152)],
    prise=dict(pos=(0, 0, 0), largeur=0.030, axe_fermeture="x",
               serrage_max=0.0, force_max=10.0,
               note="objet mou deja pince : ne pas fermer sous 30 mm"),
)

# ---------------------------------------------------------------------------
# Rouleau de sparadrap médical, case 8 ("rouleau"). Cylindre CREUX :
#   Ø ext 35, Ø int 25 (paroi 5 mm), hauteur 25 mm.
# MuJoCo n'a pas de tube : anneau de N boîtes (paroi pleine, trou vide, la pince
# ou un doigt peut entrer dans le trou).
# Posé À PLAT sur une face (choix équipe), axe vertical, 25 mm de haut.
#  ATTENTION prise : serrer le Ø35 dépasse l'ouverture_max de la case 8 (33 mm) :
#  pince ouverte ~75 mm hors-tout pour une case de 73 mm de profondeur.
#  Pistes : prendre la paroi (un mors dans le trou Ø25), ou serrer en haut du
#  rouleau, au-dessus des cloisons (20 mm) et sous le sommet (25 mm).
# ROULEAU_POSE = "couche" : sur la tranche, serrage des faces planes (25 mm).
# ---------------------------------------------------------------------------
ROULEAU_POSE = "debout"          # choix équipe (2 déc.) : posé à plat sur une face
R_EXT, R_INT, H_ROUL, N_SEG = 0.0175, 0.0125, 0.025, 24


def mat2quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return (w, x, y, z)


def anneau(nom, r_ext, r_int, h, n, axe, rgba):
    """Tube d'axe `axe` ("x" ou "z") centré sur l'origine, en n boîtes jointives.
    Une facette est toujours en bas pour qu'il repose à plat sans rouler."""
    A = np.array([1.0, 0, 0]) if axe == "x" else np.array([0, 0, 1.0])
    U = np.array([0, 1.0, 0]) if axe == "x" else np.array([1.0, 0, 0])
    V = np.cross(A, U)
    r_mid, e = (r_ext + r_int) / 2, (r_ext - r_int) / 2
    t = r_ext * math.tan(math.pi / n)                  # demi-largeur : jointif à l'extérieur
    out = []
    for k in range(n):
        th = 2 * math.pi * k / n
        rad = math.cos(th) * U + math.sin(th) * V
        tan = np.cross(A, rad)
        R = np.column_stack([rad, tan, A])
        out.append(dict(nom="%s_%02d" % (nom, k), rgba=rgba, type="box",
                        pos=tuple(r_mid * rad), size=(e, t, h / 2), quat=mat2quat(R)))
    return out


ROULEAU = dict(
    masse=0.012,                 # kg, petit rouleau de sparadrap
    z_axe=R_EXT if ROULEAU_POSE == "couche" else H_ROUL / 2,
    contact='condim="6" friction="1.0 0.02 0.01"',   # ne roule pas sur sa tranche
    pieces=anneau("anneau", R_EXT, R_INT, H_ROUL, N_SEG,
                  "x" if ROULEAU_POSE == "couche" else "z", "0.96 0.94 0.88 1"),
    prise=(dict(pos=(0, 0, 0), largeur=H_ROUL, axe_fermeture="x",
                note="serrer les 2 faces planes, 25 mm")
           if ROULEAU_POSE == "couche" else
           dict(pos=(0, 0, 0), largeur=2 * R_EXT, axe_fermeture="x",
                note="serrer le diametre exterieur, 35 mm > ouverture_max case 8")),
)

# ---------------------------------------------------------------------------
# Ciseaux, case 9, posés à plat. D'après la photo cotée (2 déc.) :
#   longueur 152 mm, largeur des anneaux 65 mm, poignées épaisses de 10 mm,
#   lames (2 lames collées modélisées en UNE seule) épaisses de 3 mm.
# Repère : x le long des ciseaux (pointe vers +x), origine sur la vis du pivot,
#   z = plan médian des poignées. Cotes relevées sur la photo (0,18 mm/pixel).
# Poignées = anneaux de capsules de rayon 5 mm (épaisseur 10 mm).
# La case (95 x 140 mm) est plus petite que les ciseaux : ils n'y entrent qu'en
# biais. L'angle est cherché automatiquement (placer_dans_case).
# ---------------------------------------------------------------------------
MM = 0.001
R_POIGNEE = 5 * MM
TURQUOISE, LAME = "0.10 0.72 0.62 1", "0.45 0.50 0.58 1"   # lame foncée : visible sur le plateau blanc


def boucle(nom, pts_mm, rgba):
    """Anneau fermé de capsules passant par pts (mm, plan z=0)."""
    P = [np.array([x, y, 0.0]) * MM for x, y in pts_mm]
    return [dict(nom="%s_%d" % (nom, k), rgba=rgba, type="capsule",
                 fromto=tuple(P[k]) + tuple(P[(k + 1) % len(P)]), r=R_POIGNEE)
            for k in range(len(P))]


def capsule(nom, a_mm, b_mm, rgba):
    return dict(nom=nom, rgba=rgba, type="capsule", r=R_POIGNEE,
                fromto=(a_mm[0] * MM, a_mm[1] * MM, 0, b_mm[0] * MM, b_mm[1] * MM, 0))


def lame(nom, x0, x1, demi_largeur):
    return dict(nom=nom, rgba=LAME, type="box", densite=7800,
                pos=((x0 + x1) / 2 * MM, 0, 0), size=((x1 - x0) / 2 * MM, demi_largeur * MM, 1.5 * MM))


_ellipse = [(-53 + 19 * math.cos(t), -27 + 12 * math.sin(t))
            for t in np.linspace(0, 2 * math.pi, 10, endpoint=False)]
CISEAUX = dict(
    masse=0.045,                 # kg ; lames acier (densité 7800), le reste en plastique
    z_axe=R_POIGNEE,             # repose sur les poignées
    pieces=(
        # anneau du haut (allongé, bord intérieur cranté sur la photo)
        boucle("anneau_haut", [(-80, 6), (-71, 16), (-46, 16), (-31, 8), (-37, -3), (-75, -3)], TURQUOISE)
        + [capsule("bras_haut", (-31, 5), (-6, 3), TURQUOISE)]
        # anneau du bas (plus rond)
        + boucle("anneau_bas", _ellipse, TURQUOISE)
        + [capsule("bras_bas", (-36, -19), (-6, -3), TURQUOISE),
           dict(nom="corps", rgba=TURQUOISE, type="box", pos=(-8 * MM, 0, 0), size=(6 * MM, 6 * MM, 5 * MM))]
        # lame unique, effilée en 3 tronçons, pointe à +67 mm (152 mm au total)
        + [lame("lame_1", -4, 22, 6), lame("lame_2", 22, 44, 4), lame("lame_3", 44, 67, 2),
           dict(nom="vis", rgba="0.5 0.5 0.55 1", type="cylinder", visuel=True,
                fromto=(0, 0, -2 * MM, 0, 0, 2 * MM), r=4 * MM)]
    ),
    # prise par le dessus sur le corps en plastique près du pivot, mors fermant
    # en travers des ciseaux (y objet) : ~12 mm de large, 10 mm d'épaisseur
    prise=dict(pos=(-8 * MM, 0, 0), largeur=0.012, axe_fermeture="y_objet",
               note="corps plastique pres du pivot"),
    placement="auto",            # orientation cherchée pour tenir dans la case
)

# ---------------------------------------------------------------------------
# Boîte de sparadrap 3M Micropore, case 5 : remplace le pansement thoracique
# (trop plat pour être saisi). Le corps garde le nom de la case,
# "pansement_thoracique", pour rester aligné avec cases.json et la keyframe.
# D'après la photo cotée (2 déc.) : 87 x 58 mm vue de dessus, 34 mm d'épaisseur,
# posée à plat comme sur la photo. Coins arrondis (rayon ~6 mm sur la photo) :
# 2 boîtes en croix + 4 cylindres verticaux aux coins = rectangle à coins ronds.
# 87 mm selon y (largeur de la case, 105 mm), 58 mm selon x (profondeur, 100 mm).
# ---------------------------------------------------------------------------
BX, BY, BH, BR = 0.058, 0.087, 0.034, 0.006      # profondeur x, largeur y, hauteur, rayon coins
_cx, _cy = BX / 2 - BR, BY / 2 - BR
BLANC, BLEU = "0.96 0.96 0.97 1", "0.35 0.62 0.85 1"
BOITE_MICROPORE = dict(
    masse=0.055,                 # kg, boîtier plastique + 1 rouleau 2,5 cm x 9,14 m
    z_axe=BH / 2,
    pieces=[
        dict(nom="croix_x", rgba=BLANC, type="box", pos=(0, 0, 0), size=(BX / 2, _cy, BH / 2)),
        dict(nom="croix_y", rgba=BLANC, type="box", pos=(0, 0, 0), size=(_cx, BY / 2, BH / 2)),
    ] + [dict(nom="coin_%d" % k, rgba=BLANC, type="cylinder", r=BR,
              fromto=(sx * _cx, sy * _cy, -BH / 2, sx * _cx, sy * _cy, BH / 2))
         for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)))]
    + [  # étiquette bleue sur le dessus (décor, sans contact ni masse)
        dict(nom="etiquette", rgba=BLEU, type="box", visuel=True,
             pos=(0, 0, BH / 2 + 0.0002), size=(BX / 2 - 0.006, BY / 2 - 0.006, 0.0003))],
    # prise par le dessus en travers des 58 mm (<= ouverture_max 65 mm de la case 5),
    # assez haut pour que les mors restent au-dessus des cloisons (20 mm) :
    # la boîte en dépasse de 14 mm -> serrer vers 27 mm du fond
    prise=dict(pos=(0, 0, 0.010), largeur=BX, axe_fermeture="x",
               note="serrer les faces de 58 mm, au-dessus des cloisons"),
)

# ---------------------------------------------------------------------------
# Boîte de Doliprane (demande utilisateur 2026-12-03) : pavé jaune 76 x 42 x 19 mm,
# posé à plat, dans la case 7 (devant la seringue, côté droit du robot ; case prévue
# pour la pince stylo, vide). Nouveau corps "doliprane" (absent de cases.json).
# Case 7 = 173 (y) x 73 (x) mm : placer_dans_case() met les 76 mm selon y.
# Les cloisons font 20 mm de haut : la boîte (19 mm) NE DÉPASSE PAS -> prise par le
# dessus en descendant les mors dans la case, de part et d'autre des 42 mm
# (jeu ~15 mm de chaque côté selon x).
# ---------------------------------------------------------------------------
DL, DW, DH = 0.076, 0.042, 0.019                  # longueur, largeur, hauteur
BOITE_DOLIPRANE = dict(
    case=7,
    placement="auto",
    masse=0.020,                 # kg, boîte carton + 8 comprimés
    z_axe=DH / 2,
    pieces=[dict(nom="boite", rgba="1.0 0.82 0.05 1", type="box", pos=(0, 0, 0),
                 size=(DL / 2, DW / 2, DH / 2))],
    prise=dict(pos=(0, 0, 0), largeur=DW, axe_fermeture="y",
               note="serrer les faces de 42 mm ; la boîte ne dépasse pas des cloisons"),
)

# ---------------------------------------------------------------------------
# Pack de 8 unidoses de sérum physiologique (demande utilisateur 2026-12-03), d'après
# le schéma coté. Une unidose, hauteur totale 80 mm dans les 2 vues :
#   corps   14,5 (face) x 12 (côté) x 57 de haut
#   épaule  triangle de la vue de face, 5 mm de haut, 14,5 -> 3 mm : 3 marches
#           (MuJoCo n'a pas de trapèze), 7 mm d'épaisseur (bloc de la vue de côté)
#   col     2 x 2 x 7 mm
#   bouchon 11 (face) x 7 (côté) x 11 de haut (languette à tourner)
# 8 unidoses collées en 4 x 2 = UN seul corps rigide (stocké, rien ne bouge) :
# 2 bandes de 4 dos à dos -> 58 mm (4 x 14,5, selon y objet) x 24 mm (2 x 12, selon x).
# Posé DEBOUT (comme la vue de dessous du schéma), dans la case 4 = grande case
# derrière les ciseaux (« en dessous » dans la vue avant en haut), prévue pour le
# pansement compressif et vide. Nouveau corps "serum_phy" (absent de cases.json).
# Origine = centre du dessous du pack. Prise : serrer les 24 mm, à 40 mm du fond
# (20 mm au-dessus des cloisons), mors fermant selon x objet.
# ---------------------------------------------------------------------------
SF, SC, SH = 0.0145, 0.012, 0.057                 # corps : face, côté, hauteur
SERUM_CLAIR, SERUM_BOUCHON = "0.86 0.93 0.99 0.75", "0.80 0.90 1.0 0.95"


def unidose(k, cx, cy):
    p = []
    p.append(dict(nom="u%d_corps" % k, rgba=SERUM_CLAIR, type="box",
                  pos=(cx, cy, SH / 2), size=(SC / 2, SF / 2, SH / 2)))
    for j, larg in enumerate((0.012, 0.0075, 0.003)):        # épaule en 3 marches
        h = 0.005 / 3
        p.append(dict(nom="u%d_epaule%d" % (k, j), rgba=SERUM_CLAIR, type="box",
                      pos=(cx, cy, SH + h * (j + 0.5)), size=(0.0035, larg / 2, h / 2)))
    p.append(dict(nom="u%d_col" % k, rgba=SERUM_CLAIR, type="box",
                  pos=(cx, cy, 0.062 + 0.0035), size=(0.001, 0.001, 0.0035)))
    p.append(dict(nom="u%d_bouchon" % k, rgba=SERUM_BOUCHON, type="box",
                  pos=(cx, cy, 0.069 + 0.0055), size=(0.0035, 0.0055, 0.0055)))
    return p


def coucher(pieces, h_tot):
    """Pack debout -> couché sur sa plus grande face (58 x 80) : rotation de 90° autour
    de y, (x, y, z) -> (z - h_tot/2, y, -x). Les 24 mm d'épaisseur deviennent la hauteur ;
    origine au centre du pack."""
    out = []
    for p in pieces:
        (x, y, z), (sx, sy, sz) = p["pos"], p["size"]
        out.append(dict(p, pos=(z - h_tot / 2, y, -x), size=(sz, sy, sx)))
    return out


# "a_plat" (demande utilisateur 2026-12-03) : plus grande face (58 x 80 mm) au sol,
# 24 mm de haut ; "debout" : comme la vue de dessous du schéma, 80 mm de haut.
SERUM_POSE = "a_plat"
_pieces_serum = sum([unidose(4 * i + j, (i - 0.5) * SC, (j - 1.5) * SF)
                     for i in range(2) for j in range(4)], [])
PACK_SERUM = dict(
    case=4,
    placement="auto",
    masse=0.050,                 # kg, 8 x (5 ml + ~1,3 g de plastique)
    pieces=coucher(_pieces_serum, 0.080) if SERUM_POSE == "a_plat" else _pieces_serum,
    **(dict(z_axe=SC,            # origine au centre, 12 mm au-dessus du fond
            # couché : 24 mm de haut, dépasse des cloisons (20 mm) de 4 mm seulement ->
            # mors à descendre dans la case, serrer les 58 mm au milieu des corps
            prise=dict(pos=(SH / 2 - 0.040, 0, 0), largeur=4 * SF, axe_fermeture="y_objet",
                       note="serrer les 58 mm (4 unidoses) au milieu des corps"))
       if SERUM_POSE == "a_plat" else
       dict(z_axe=0.0,           # origine sur le dessous
            prise=dict(pos=(0, 0, 0.040), largeur=2 * SC, axe_fermeture="x_objet",
                       note="serrer les 24 mm (2 rangees), 20 mm au-dessus des cloisons"))),
)

OBJETS_MED = {"seringue": SERINGUE, "gaz": COMPRESSE, "pansement_thoracique": BOITE_MICROPORE,
              "rouleau": ROULEAU, "ciseaux": CISEAUX, "doliprane": BOITE_DOLIPRANE,
              "serum_phy": PACK_SERUM}

# Cylindres orange de test de PC-simu (cases sans objet modélisé) :
# False = on ne les met PAS dans la scène, seules les cases modélisées ont un objet.
GARDER_CYLINDRES_TEST = False


# ---------------------------------------------------------------------------
def volume(p):
    if p["type"] in ("cylinder", "capsule"):
        a, b = np.array(p["fromto"][:3]), np.array(p["fromto"][3:])
        v = math.pi * p["r"] ** 2 * np.linalg.norm(b - a)
        return v + (4 / 3 * math.pi * p["r"] ** 3 if p["type"] == "capsule" else 0)
    sx, sy, sz = p["size"]
    return 8 * sx * sy * sz


def f(v):
    return " ".join("%.4f" % x for x in v)


def densites(obj):
    """Densité par pièce : imposée ('densite') ou commune, pour totaliser obj['masse']."""
    reelles = [p for p in obj["pieces"] if not p.get("visuel")]
    m_fixe = sum(p["densite"] * volume(p) for p in reelles if "densite" in p)
    v_libre = sum(volume(p) for p in reelles if "densite" not in p)
    rho = (obj["masse"] - m_fixe) / v_libre
    assert rho > 0, "masse trop faible pour les pièces à densité imposée"
    return {p["nom"]: p.get("densite", rho) for p in reelles}


# ---- placement automatique dans une case (objet plus grand que la case) ----
def empreinte(obj):
    """Points (x, y) couvrant la surface au sol de l'objet, dans son repère."""
    pts = []
    for p in obj["pieces"]:
        if p.get("visuel"):
            continue
        a, b = (np.array(p["fromto"][0:2]), np.array(p["fromto"][3:5])) if "fromto" in p else (None, None)
        if p["type"] == "cylinder" and np.linalg.norm(b - a) > 1e-9:
            # cylindre COUCHÉ : rectangle (longueur x diamètre), sans arrondi aux bouts
            u = (b - a) / np.linalg.norm(b - a)
            n = np.array([-u[1], u[0]]) * p["r"]
            pts += [a + n, a - n, b + n, b - n]
        elif p["type"] in ("cylinder", "capsule"):
            # capsule (bouts arrondis) ou cylindre debout (disque)
            for s in np.linspace(0, 1, 15):
                c = a + s * (b - a)
                for t in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                    pts.append(c + p["r"] * np.array([math.cos(t), math.sin(t)]))
        else:
            sx, sy, _ = p["size"]
            for cx in (-sx, sx):
                for cy in (-sy, sy):
                    pts.append(np.array(p["pos"][:2]) + [cx, cy])
    return np.array(pts)


def quat_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)


def placer_dans_case(obj, taille_x, taille_y):
    """Cherche l'angle (et le retournement) qui laisse le plus de jeu dans la case.
    Renvoie (quat, décalage xy du repère objet / centre de case, jeu mini en m, angle deg, retourné)."""
    P0 = empreinte(obj)
    best = None
    for retourne in (False, True):
        P = P0 * [1, -1] if retourne else P0          # retourné = miroir en y
        for deg in np.arange(0, 180, 0.25):
            t = math.radians(deg)
            R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
            Q = P @ R.T
            lo, hi = Q.min(0), Q.max(0)
            jeu = min(taille_x - (hi[0] - lo[0]), taille_y - (hi[1] - lo[1])) / 2
            if best is None or jeu > best[2]:
                best = (deg, retourne, jeu, -(lo + hi) / 2)
    deg, retourne, jeu, dec = best
    qz = (math.cos(math.radians(deg) / 2), 0, 0, math.sin(math.radians(deg) / 2))
    q = quat_mul(qz, (0, 1, 0, 0)) if retourne else qz
    return q, dec, jeu, deg, retourne


def corps_xml(nom, obj, pos, quat=(1, 0, 0, 0)):
    rho = densites(obj)
    L = ['  <body name="%s" pos="%s" quat="%s">' % (nom, f(pos), " ".join("%.6f" % q for q in quat)),
         '    <freejoint name="%s_free"/>' % nom]
    for p in obj["pieces"]:
        g = '    <geom name="%s_%s" type="%s" ' % (nom, p["nom"], p["type"])
        if p["type"] in ("cylinder", "capsule"):
            g += 'fromto="%s" size="%.4f" ' % (f(p["fromto"]), p["r"])
        else:
            g += 'pos="%s" size="%s" ' % (f(p["pos"]), f(p["size"]))
            if "quat" in p:
                g += 'quat="%s" ' % " ".join("%.6f" % q for q in p["quat"])
        if p.get("visuel"):      # décor : ni contact ni masse
            L.append(g + 'contype="0" conaffinity="0" density="0" rgba="%s"/>' % p["rgba"])
        else:
            L.append(g + 'density="%.1f" rgba="%s" %s/>' % (rho[p["nom"]], p["rgba"], obj.get("contact", CONTACT)))
    pr = obj["prise"]
    L.append('    <site name="%s_prise" pos="%s" size="0.006" rgba="1 0 1 1" group="0"/>'
             % (nom, f(pr["pos"])))
    L.append("  </body>")
    return "\n".join(L)


def lire_objets_test():
    """Corps de objets.xml (généré par build_scene.py) : nom -> (bloc xml, pos, demi-hauteur)."""
    s = (ICI / "objets.xml").read_text()
    res = {}
    for bloc in re.findall(r"  <body .*?</body>", s, re.S):
        nom = re.search(r'name="(\w+)"', bloc).group(1)
        pos = np.array(re.search(r'pos="([^"]+)"', bloc).group(1).split(), float)
        hh = float(re.search(r'size="\S+ (\S+)"', bloc).group(1))
        res[nom] = (bloc, pos, hh)
    return res


def build():
    import json
    num = json.load(open(ICI / "cases.json"))["cases"]
    cases = {c["nom"]: c for c in num.values()}
    tous = lire_objets_test()                      # 1 cylindre de test par case, nommé comme la case
    n_tests = len(tous)
    # case réellement occupée par chaque objet modélisé (champ "case", sinon la sienne)
    case_de = {n: num[str(o["case"])]["nom"] if "case" in o else n for n, o in OBJETS_MED.items()}
    occupees = set(case_de.values())
    # ordre des corps (= ordre de la keyframe) : celui de objets.xml, puis les
    # objets nouveaux qui n'ont pas de cylindre de test à leur nom (ex. doliprane)
    tests = {k: v for k, v in tous.items()
             if k in OBJETS_MED or (GARDER_CYLINDRES_TEST and k not in occupees)}
    tests.update({k: (None, None, None) for k in OBJETS_MED if k not in tous})
    blocs, poses, quats = [], [], []
    for nom, (bloc, pos, hh) in tests.items():
        q = (1, 0, 0, 0)
        if nom in OBJETS_MED:
            obj = OBJETS_MED[nom]
            cible = case_de[nom]
            _, pos, hh = tous[cible]                # position du cylindre de test de la case
            fond = pos[2] - hh - 0.001             # cf. build_scene.build()
            p = np.array([pos[0], pos[1], fond + obj["z_axe"] + 0.001])
            if cible != nom:
                print("  %s : dans la case de %s" % (nom, cible))
            if obj.get("placement") == "auto":
                ty, tx = cases[cible]["taille"]     # taille = [largeur u -> y, profondeur v -> x]
                q, dec, jeu, deg, ret = placer_dans_case(obj, tx, ty)
                p[:2] += dec
                print("  %s : angle %.2f deg%s, jeu mini %.1f mm de chaque côté" % (
                    nom, deg, ", retourné" if ret else "", jeu * 1000))
                if jeu < 0:
                    print("  !! %s NE TIENT PAS dans sa case" % nom)
            blocs.append(corps_xml(nom, obj, p, q))
        else:
            p = pos
            blocs.append(bloc)
        poses.append(p)
        quats.append(q)
    (ICI / "objets_medicaux.xml").write_text(
        '<mujoco model="objets_medicaux">\n<!-- GÉNÉRÉ par objets_medicaux.py -->\n'
        + "\n".join(blocs) + "\n</mujoco>\n")

    # robot : copie de g1_tars.xml avec la partie objets de la keyframe recalée
    g = (ICI / "g1_tars.xml").read_text()
    q = re.search(r'qpos="([^"]*)"', g).group(1).split()
    n_robot = len(q) - 7 * n_tests                 # keyframe d'origine : robot + 9 objets de test
    q = q[:n_robot] + sum([["%.4f" % c for c in p] + ["%.6f" % c for c in qu]
                           for p, qu in zip(poses, quats)], [])
    g = re.sub(r'qpos="[^"]*"', 'qpos="%s"' % " ".join(q), g, count=1)
    g = sangles.inserer(g)                         # triangles épaule -> plateau
    (ICI / "g1_tars_medical.xml").write_text(g)

    s = (ICI / "scene_tars.xml").read_text()
    s = s.replace('file="g1_tars.xml"', 'file="g1_tars_medical.xml"')
    s = s.replace('file="objets.xml"', 'file="objets_medicaux.xml"')
    s = s.replace('model="tars_bench"', 'model="tars_bench_medical"')
    (ICI / "scene_medicale.xml").write_text(s)

    print("écrit dans %s : objets_medicaux.xml, g1_tars_medical.xml, scene_medicale.xml" % ICI)
    for nom, p in zip(tests, poses):
        print("  %-22s %-9s %s" % (nom, "MODÈLE" if nom in OBJETS_MED else "cylindre", np.round(p, 4)))

    # scène principale : G1-D sur base mobile (scene/scene_g1d_medicale.xml)
    import build_scene_g1d
    build_scene_g1d.build()


if __name__ == "__main__":
    build()
