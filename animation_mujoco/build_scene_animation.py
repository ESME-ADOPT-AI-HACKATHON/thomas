"""Scène d'ANIMATION (pitch du hackathon) : poste de combat avec mur de sacs de sable,
le robot G1-D qui porte son plateau fixé au torse, et un décor purement visuel.

GÉNÈRE (ne pas éditer à la main) :
  animation_mujoco/scene_animation.xml
depuis :
  - models/g1_dex1.xml           robot G1-D + Dex1-1
  - scene/plateau.xml            plateau 9 cases (copie PC-simu), FIXÉ sur torso_link
                                 (pour le pitch, le plateau est porté par le robot)
  - scene/objets_medicaux.xml    objets (objets/objets_medicaux.py), recalés sur le torse

Règles :
  - DÉCOR = aucun joint, contype="0" conaffinity="0" : zéro coût de physique, rendu seul.
  - Seuls le robot, le plateau et les objets médicaux sont physiques.
  - Le reste du projet (scene/, remise/) n'est pas modifié.

    python3 ~/tars_med_ws/animation_mujoco/build_scene_animation.py
    python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/animation_mujoco/scene_animation.xml
"""
import pathlib
import re
import sys

import mujoco
import numpy as np

ICI = pathlib.Path(__file__).resolve().parent
W = ICI.parent
MODELE = W / "models" / "g1_dex1.xml"
SORTIE = ICI / "scene_animation.xml"
sys.path.insert(0, str(W / "scene"))
from build_scene_g1d import (PINCE_OUVERTE, REPOS, TORSE_PCSIMU,  # noqa: E402
                             contenu)
sys.path.insert(0, str(ICI))
import textures  # noqa: E402

# ---- disposition du monde (m) ; le robot démarre en (0, 0), regarde vers +x ------------
GAB = (1.0, 1.0, 1.2)   # gabion (type HESCO) : profondeur x, largeur y, hauteur (m)
MUR_X = 3.0             # face avant du mur de gabions (côté ennemi = +x)
ARR = MUR_X - GAB[0]    # face arrière (côté soldats) = 2.0
MUR_N = 5               # gabions en ligne -> mur de 5 m ; + 1 retour de chaque côté
MUR_L = MUR_N * GAB[1]
SAC = (0.24, 0.15, 0.07)  # demi-axes d'un sac de sable (quelques sacs éboulés)
GRAINE = 7

rng = np.random.default_rng(GRAINE)
DECOR = 'contype="0" conaffinity="0" group="1"'


def g(type_, size, pos, mat=None, rgba=None, quat=None, euler=None, nom=None, extra=""):
    """Une ligne <geom> de décor (sans collision)."""
    a = ['<geom']
    if nom:
        a.append('name="%s"' % nom)
    a.append('type="%s" size="%s" pos="%s"' % (type_, " ".join("%.4g" % v for v in size),
                                                " ".join("%.4f" % v for v in pos)))
    if quat is not None:
        a.append('quat="%s"' % " ".join("%.5f" % v for v in quat))
    if euler is not None:
        a.append('euler="%s"' % " ".join("%.4f" % v for v in euler))
    if mat:
        a.append('material="%s"' % mat)
    if rgba is not None:
        a.append('rgba="%s"' % " ".join("%.3f" % v for v in rgba))
    a.append(DECOR + " " + extra + "/>")
    return " ".join(a)


def varier(rgb, amp=0.06):
    c = np.clip(np.array(rgb) * (1 + rng.uniform(-amp, amp)) + rng.uniform(-amp / 3, amp / 3, 3), 0, 1)
    return (*c, 1)


# ---- éléments ------------------------------------------------------------------------
SAC_RGB = (0.62, 0.55, 0.40)


def gabion_mesh(n=10, bombe=0.025):
    """Maillage des 4 faces latérales d'un gabion, centré en x/y, base à z = 0, avec
    coordonnées de texture en mètres (texture gabion.png = 1 m x 1 m raccordable).
    Les faces sont légèrement bombées (toile pleine de terre retenue par le grillage)."""
    D, Wd, H = GAB
    ez = np.array([0.0, 0.0, 1.0])
    V, T, F = [], [], []
    for nrm, L in (((1, 0, 0), Wd), ((0, 1, 0), D), ((-1, 0, 0), Wd), ((0, -1, 0), D)):
        nrm = np.array(nrm, float)
        a = np.cross(ez, nrm)                                   # horizontal, face vue de dehors
        c = nrm * (D / 2 if nrm[0] else Wd / 2)
        base = len(V)
        nz = int(n * H)
        for j in range(nz + 1):
            t = j / nz
            for i in range(n + 1):
                s = i / n
                b = bombe * np.sin(np.pi * s) * np.sin(np.pi * min(1.0, t * 1.15)) ** 0.7
                V.append(c + a * (s - 0.5) * L + ez * t * H + nrm * b)
                T.append((s * L, t * H))
        for j in range(nz):
            for i in range(n):
                k = base + j * (n + 1) + i
                F += [(k, k + 1, k + n + 2), (k, k + n + 2, k + n + 1)]
    fmt = lambda arr: " ".join("%.5g" % v for p in arr for v in p)
    return '    <mesh name="gabion" vertex="%s" texcoord="%s" face="%s"/>\n' % (
        fmt(V), fmt(T), " ".join("%d" % v for f in F for v in f))


def gabion(nom, x, y, lacet=0.0):
    """Un gabion posé en (x, y) (centre), lacet en rad."""
    D, Wd, H = GAB
    metal, toile = (0.55, 0.56, 0.58, 1), (0.74, 0.65, 0.48, 1)
    L = ['<body name="%s" pos="%.3f %.3f 0" euler="0 0 %.4f">' % (nom, x, y, lacet),
         '<geom type="mesh" mesh="gabion" material="gabion" %s/>' % DECOR,
         g("box", (D / 2 - 0.01, Wd / 2 - 0.01, 0.02), (0, 0, H - 0.05), mat="gabion_terre")]  # terre
    for sx in (-1, 1):                                    # rebord de toile replié + fil du haut
        L.append(g("box", (0.018, Wd / 2 + 0.005, 0.025), (sx * (D / 2 - 0.005), 0, H - 0.02), mat="gabion", rgba=toile))
        L.append(g("cylinder", (0.004, Wd / 2 + 0.01), (sx * (D / 2 + 0.012), 0, H - 0.004), rgba=metal,
                   euler=(np.pi / 2, 0, 0)))
    for sy in (-1, 1):
        L.append(g("box", (D / 2 + 0.005, 0.018, 0.025), (0, sy * (Wd / 2 - 0.005), H - 0.02), mat="gabion", rgba=toile))
        L.append(g("cylinder", (0.004, D / 2 + 0.01), (0, sy * (Wd / 2 + 0.012), H - 0.004), rgba=metal,
                   euler=(0, np.pi / 2, 0)))
    for sx in (-1, 1):                                    # montants d'angle (spirales de jonction)
        for sy in (-1, 1):
            L.append(g("cylinder", (0.008, H / 2), (sx * (D / 2 + 0.008), sy * (Wd / 2 + 0.008), H / 2), rgba=metal))
    return L + ['</body>']


def fusil(nom, pos, lacet=0.0, tangage=0.0):
    """Fusil d'assaut low-poly, canon selon +x local. Corps séparé (sera animé plus tard)."""
    noir, gris = (0.08, 0.08, 0.08, 1), (0.18, 0.18, 0.17, 1)
    L = ['<body name="%s" pos="%.4f %.4f %.4f" euler="0 %.4f %.4f">' % (nom, *pos, tangage, lacet),
         g("box", (0.17, 0.022, 0.035), (0.0, 0, 0), rgba=gris),                    # boîtier
         g("box", (0.12, 0.024, 0.028), (0.25, 0, 0.002), rgba=noir),               # garde-main
         g("cylinder", (0.009, 0.14), (0.49, 0, 0.012), rgba=noir, euler=(0, np.pi / 2, 0)),  # canon
         g("box", (0.02, 0.015, 0.012), (0.62, 0, 0.012), rgba=noir),               # cache-flamme
         g("box", (0.11, 0.02, 0.03), (-0.27, 0, -0.01), rgba=noir),                # crosse
         g("box", (0.02, 0.022, 0.06), (-0.38, 0, -0.02), rgba=noir),               # plaque de couche
         g("box", (0.022, 0.017, 0.06), (0.06, 0, -0.085), rgba=noir, euler=(0, 0.25, 0)),   # chargeur
         g("box", (0.018, 0.016, 0.045), (-0.08, 0, -0.07), rgba=noir, euler=(0, -0.3, 0)),  # poignée
         g("cylinder", (0.017, 0.07), (0.0, 0, 0.065), rgba=noir, euler=(0, np.pi / 2, 0)),  # lunette
         g("box", (0.012, 0.01, 0.02), (0.0, 0, 0.04), rgba=noir),
         '</body>']
    return L


def caisse_munitions(nom, pos, lacet=0.0, taille=(0.30, 0.16, 0.13), z0=0.0):
    vert, fonce = (0.27, 0.31, 0.19, 1), (0.18, 0.21, 0.13, 1)
    lx, ly, lz = taille
    return ['<body name="%s" pos="%.3f %.3f %.3f" euler="0 0 %.3f">' % (nom, pos[0], pos[1], z0 + lz, lacet),
            g("box", (lx, ly, lz), (0, 0, 0), rgba=varier(vert[:3], 0.04)),
            g("box", (lx * 1.01, ly * 1.01, 0.012), (0, 0, lz - 0.012), rgba=fonce),
            g("box", (0.04, ly * 1.02, 0.02), (lx * 0.6, 0, lz * 0.2), rgba=fonce),
            g("box", (0.04, ly * 1.02, 0.02), (-lx * 0.6, 0, lz * 0.2), rgba=fonce),
            g("box", (0.05, 0.012, 0.015), (0, ly + 0.01, lz * 0.5), rgba=(0.6, 0.6, 0.55, 1)),
            '</body>']


def caisse_bois(nom, pos, cote=0.25, lacet=0.0):
    bois, bois2 = (0.55, 0.40, 0.24), (0.42, 0.30, 0.17, 1)
    L = ['<body name="%s" pos="%.3f %.3f %.3f" euler="0 0 %.3f">' % (nom, pos[0], pos[1], pos[2] + cote, lacet),
         g("box", (cote, cote, cote), (0, 0, 0), mat="bois", rgba=varier(bois, 0.05))]
    for s in (-1, 1):                                    # renforts
        L.append(g("box", (cote * 1.01, 0.025, cote * 1.01), (0, s * cote * 0.7, 0), rgba=bois2))
    L.append(g("box", (cote * 1.01, cote * 1.01, 0.02), (0, 0, cote * 0.0), rgba=bois2))
    return L + ['</body>']


def baril(nom, pos, rgb=(0.20, 0.28, 0.18), couche=False):
    L = ['<body name="%s" pos="%.3f %.3f %.3f"%s>' % (nom, pos[0], pos[1], 0.29 if couche else 0.44,
                                                      ' euler="1.5708 0 0.4"' if couche else "")]
    L.append(g("cylinder", (0.29, 0.44), (0, 0, 0), mat="metal", rgba=varier(rgb, 0.05)))
    for z in (-0.25, 0.0, 0.25):
        L.append(g("cylinder", (0.295, 0.012), (0, 0, z), rgba=(0.12, 0.15, 0.10, 1)))
    return L + ['</body>']


def jerrican(nom, pos, lacet=0.0):
    v = (0.24, 0.29, 0.17, 1)
    return ['<body name="%s" pos="%.3f %.3f 0.235" euler="0 0 %.3f">' % (nom, pos[0], pos[1], lacet),
            g("box", (0.175, 0.08, 0.235), (0, 0, 0), rgba=v),
            g("box", (0.10, 0.02, 0.02), (0, 0, 0.255), rgba=v),
            g("cylinder", (0.025, 0.025), (0.13, 0, 0.25), rgba=(0.15, 0.15, 0.12, 1)),
            '</body>']


def tente(nom, pos):
    """Tente de commandement / poste de secours, toile kaki."""
    x, y = pos
    toile, toile2 = (0.36, 0.38, 0.26, 1), (0.30, 0.32, 0.21, 1)
    lx, ly, h, faite = 1.6, 2.2, 1.6, 2.6
    pente = np.arctan2(faite - h, lx)
    demi = np.hypot(lx, faite - h) / 2
    L = ['<body name="%s" pos="%.3f %.3f 0">' % (nom, x, y),
         g("box", (0.015, ly, h / 2), (-lx, 0, h / 2), rgba=toile2),               # paroi arrière
         g("box", (lx, 0.015, h / 2), (0, ly, h / 2), rgba=toile2),                # côtés
         g("box", (lx, 0.015, h / 2), (0, -ly, h / 2), rgba=toile2)]
    for s in (-1, 1):                                                              # toit
        L.append(g("box", (demi, ly * 1.04, 0.012), (s * lx / 2, 0, (h + faite) / 2), rgba=toile,
                   euler=(0, s * pente, 0)))
    for s in (-1, 1):                                                              # pignons
        L.append(g("box", (lx * 0.5, 0.012, (faite - h) / 2 * 0.98), (0, s * ly, h + (faite - h) / 4), rgba=toile2))
    L.append(g("box", (0.012, 0.6, h / 2 * 0.98), (lx + 0.01, -ly + 0.62, h / 2), rgba=toile))  # pan de porte
    for py in (-ly, ly):                                                           # mâts
        L.append(g("cylinder", (0.02, faite / 2), (0, py, faite / 2), rgba=(0.2, 0.2, 0.18, 1)))
    return L + ['</body>']


def brancard(nom, pos, lacet=0.0):
    return ['<body name="%s" pos="%.3f %.3f 0" euler="0 0 %.3f">' % (nom, pos[0], pos[1], lacet),
            g("cylinder", (0.02, 1.1), (0, 0.27, 0.1), euler=(0, np.pi / 2, 0), rgba=(0.25, 0.25, 0.22, 1)),
            g("cylinder", (0.02, 1.1), (0, -0.27, 0.1), euler=(0, np.pi / 2, 0), rgba=(0.25, 0.25, 0.22, 1)),
            g("box", (0.95, 0.27, 0.008), (0, 0, 0.11), rgba=(0.30, 0.33, 0.22, 1)),
            g("box", (0.02, 0.02, 0.05), (0.8, 0.27, 0.05), rgba=(0.2, 0.2, 0.2, 1)),
            g("box", (0.02, 0.02, 0.05), (0.8, -0.27, 0.05), rgba=(0.2, 0.2, 0.2, 1)),
            g("box", (0.02, 0.02, 0.05), (-0.8, 0.27, 0.05), rgba=(0.2, 0.2, 0.2, 1)),
            g("box", (0.02, 0.02, 0.05), (-0.8, -0.27, 0.05), rgba=(0.2, 0.2, 0.2, 1)),
            '</body>']


def sac_medical(nom, pos, lacet=0.0):
    return ['<body name="%s" pos="%.3f %.3f 0.11" euler="0 0 %.3f">' % (nom, pos[0], pos[1], lacet),
            g("box", (0.22, 0.14, 0.11), (0, 0, 0), rgba=(0.30, 0.33, 0.22, 1)),
            g("box", (0.07, 0.022, 0.003), (0, 0, 0.112), rgba=(0.75, 0.1, 0.1, 1)),
            g("box", (0.022, 0.07, 0.003), (0, 0, 0.112), rgba=(0.75, 0.1, 0.1, 1)),
            g("capsule", (0.012, 0.12), (0, 0, 0.13), euler=(0, np.pi / 2, 0), rgba=(0.15, 0.15, 0.12, 1)),
            '</body>']


def rochers(n, zone):
    (x0, x1), (y0, y1) = zone
    L = []
    while len(L) < n:
        r = rng.uniform(0.05, 0.22)
        px, py = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if -5.0 < px < MUR_X + 0.6 and abs(py) < MUR_L / 2 + 1.0:      # zone robot / soldats / tente libre
            continue
        L.append(g("ellipsoid", (r * rng.uniform(1, 1.6), r * rng.uniform(0.8, 1.3), r * rng.uniform(0.4, 0.7)),
                   (px, py, 0.0), mat="roche",
                   rgba=varier((0.42, 0.40, 0.36), 0.12), euler=(0, 0, rng.uniform(0, np.pi))))
    return L


def decor():
    L = ['<!-- ===== DÉCOR (visuel seul, aucune physique) ===== -->',
         '<body name="decor">']
    L += rochers(22, ((-8, 9), (-8, 8)))
    # monticule de terre et quelques sacs éboulés devant le mur (côté ennemi)
    L += [g("ellipsoid", (0.55, MUR_L / 2 + 0.3, 0.22), (MUR_X + 0.35, 0.0, -0.06), mat="gabion_terre",
            rgba=(1, 1, 1, 1))]
    for k in range(4):
        L.append(g("ellipsoid", SAC, (MUR_X + rng.uniform(0.5, 1.0), rng.uniform(-2.0, 2.0), 0.05),
                   mat="sac", rgba=varier(SAC_RGB), euler=(rng.uniform(-0.3, 0.3), 0, rng.uniform(0, np.pi))))
    L.append('</body>')
    # mur de gabions : MUR_N en ligne (face avant en MUR_X) + 1 retour de chaque côté,
    # derrière les gabions d'extrémité -> abri en U de (MUR_N - 2) m pour les soldats
    for k in range(MUR_N):
        y = (k - (MUR_N - 1) / 2) * GAB[1]
        L += gabion("gabion_%d" % k, MUR_X - GAB[0] / 2 + rng.uniform(-0.03, 0.03), y, rng.uniform(-0.025, 0.025))
    for s, nom in ((-1, "gabion_retour_d"), (1, "gabion_retour_g")):
        L += gabion(nom, ARR - GAB[0] / 2 - 0.01, s * (MUR_L / 2 - GAB[1] / 2), np.pi / 2 + rng.uniform(-0.02, 0.02))
    # objets nommés (certains seront animés plus tard) : fusils posés sur le dessus,
    # crosse au bord arrière (côté soldats)
    L += fusil("fusil_A", (ARR + 0.32, 0.45, GAB[2] + 0.045), lacet=0.05, tangage=-0.02)
    L += fusil("fusil_B", (ARR + 0.32, -0.40, GAB[2] + 0.045), lacet=-0.08, tangage=-0.02)
    L += caisse_munitions("caisse_mun_1", (ARR - 0.45, 1.15), lacet=0.3)
    L += caisse_munitions("caisse_mun_2", (ARR - 0.40, 1.10), lacet=0.25, taille=(0.22, 0.12, 0.10),
                          z0=0.26)                                   # posée sur la première
    L += jerrican("jerrican", (ARR - 0.35, -1.2), lacet=1.2)
    L += caisse_bois("caisse_bois_1", (-1.3, 2.3, 0), lacet=0.2)
    L += caisse_bois("caisse_bois_2", (-1.0, 2.75, 0), cote=0.2, lacet=-0.4)
    L += caisse_bois("caisse_bois_3", (-1.2, 2.45, 0.5), cote=0.18, lacet=0.7)
    L += baril("baril_1", (1.1, -2.7))
    L += baril("baril_2", (1.75, -2.85), rgb=(0.35, 0.22, 0.12))
    L += baril("baril_3", (1.4, -3.5), couche=True)
    L += tente("tente", (-3.2, 0.3))
    L += brancard("brancard", (-0.7, -2.1), lacet=0.3)
    L += sac_medical("sac_medical", (-1.2, -1.0), lacet=-0.5)
    return "\n".join("    " + s for s in L)


ASSETS = """
    <!-- décor animation -->
    <texture type="skybox" name="ciel" builtin="gradient" rgb1="0.78 0.74 0.66" rgb2="0.36 0.46 0.58" width="512" height="3072"/>
    <texture type="2d" name="tex_terre" builtin="flat" mark="random" random="0.22" rgb1="0.48 0.40 0.29" markrgb="0.36 0.29 0.20" width="512" height="512"/>
    <!-- textures générées par animation_mujoco/textures.py -->
    <texture type="2d" name="tex_sol" file="textures/sol.png"/>
    <material name="sol" texture="tex_sol" texrepeat="1 1" reflectance="0" specular="0.03" shininess="0.02"/>
    <texture type="2d" name="tex_herbe" file="textures/herbe.png"/>
    <material name="herbe_loin" texture="tex_herbe" texuniform="true" texrepeat="0.25 0.25" specular="0.03" shininess="0.02"/>
    <texture type="2d" name="tex_gabion" file="textures/gabion.png"/>
    <material name="gabion" texture="tex_gabion" texrepeat="1 1" specular="0.08" shininess="0.05"/>
    <texture type="2d" name="tex_gabion_terre" file="textures/gabion_terre.png"/>
    <material name="gabion_terre" texture="tex_gabion_terre" texuniform="true" texrepeat="2 2" specular="0.03"/>
%s
    <texture type="2d" name="tex_toile" builtin="flat" mark="random" random="0.35" rgb1="1 1 1" markrgb="0.80 0.78 0.70" width="128" height="128"/>
    <material name="sac" texture="tex_toile" texuniform="true" texrepeat="12 12" specular="0.05" shininess="0.05"/>
    <material name="terre" texture="tex_terre" texuniform="true" texrepeat="4 4" specular="0.05"/>
    <material name="roche" specular="0.15" shininess="0.1"/>
    <material name="bois" texture="tex_toile" texrepeat="3 3" specular="0.1"/>
    <material name="metal" specular="0.4" shininess="0.4" reflectance="0.05"/>
"""

VISUEL = """  <statistic center="1.0 0 0.6" extent="3.5"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="210" elevation="-18"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.25 0.25 0.25" diffuse="0.35 0.35 0.35" specular="0.05 0.05 0.05"/>
    <map fogstart="6" fogend="22" haze="0.25" shadowclip="1.3"/>
    <rgba fog="0.72 0.70 0.64 1" haze="0.75 0.72 0.65 1"/>
  </visual>
"""

LUMIERES = """    <light name="soleil" pos="2 -3 6" dir="-0.35 0.55 -0.75" directional="true" castshadow="true"
           diffuse="0.85 0.78 0.66" specular="0.25 0.22 0.18"/>
    <light name="ciel_appoint" pos="-2 3 5" dir="0.3 -0.4 -0.85" directional="true" castshadow="false"
           diffuse="0.20 0.24 0.30" specular="0 0 0"/>
%s"""

# caméras nommées : position -> point visé
CAMERAS = {"ensemble": ((-2.2, -5.2, 3.4), (1.2, 0.1, 0.6)),
           "soldats": ((-0.4, -1.3, 1.7), (1.7, 0.3, 0.7)),
           "face": ((5.4, 0.8, 2.0), (1.0, 0.0, 0.8)),
           "dessus": ((1.0, -0.01, 8.0), (1.0, 0.0, 0.0))}


def camera_xml(nom, pos, cible):
    pos, cible = np.array(pos, float), np.array(cible, float)
    avant = (cible - pos) / np.linalg.norm(cible - pos)
    x = np.cross(avant, [0, 0, 1])
    x /= np.linalg.norm(x)
    y = np.cross(x, avant)
    return '    <camera name="%s" pos="%.3f %.3f %.3f" xyaxes="%s"/>' % (
        nom, *pos, " ".join("%.4f" % v for v in (*x, *y)))


LUMIERES = LUMIERES % "\n".join(camera_xml(n, *pc) for n, pc in CAMERAS.items())


def build():
    m0 = mujoco.MjModel.from_xml_path(str(MODELE))
    d0 = mujoco.MjData(m0)
    mujoco.mj_forward(m0, d0)
    torse = d0.xpos[m0.body("torso_link").id].copy()
    delta = torse - TORSE_PCSIMU

    x = MODELE.read_text()
    x = x.replace('meshdir="meshes"', 'meshdir="../models/meshes"')
    x = x.replace('<mujoco model="g1_dex1">', '<mujoco model="tars_med_animation">')
    x = re.sub(r"\A(<!--.*?-->)", "<!-- GÉNÉRÉ par animation_mujoco/build_scene_animation.py : ne pas éditer à la main. -->", x, 1, re.S)
    # ciel, sol, lumière : remplacés par ceux du décor
    textures.generer()                         # textures/*.png si absentes
    x = re.sub(r'\s*<texture type="skybox"[^>]*/>', "", x)
    sol = '<geom name="floor" size="0 0 0.05" type="plane" material="groundplane"'
    assert sol in x
    demi = textures.TERRAIN / 2                # sol texturé fini, centré sur l'origine
    x = x.replace(sol, '<geom name="sol_lointain" type="plane" size="0 0 0.05" pos="0 0 -0.004" material="herbe_loin" %s/>\n    '
                  % DECOR + '<geom name="floor" size="%g %g 0.05" type="plane" material="sol"' % (demi, demi))
    x = re.sub(r'\s*<light pos="0 0 3.5"[^>]*/>', "\n" + LUMIERES, x, 1)
    x = x.replace("</asset>", ASSETS % gabion_mesh() + "  </asset>", 1)
    x = x.replace("<asset>", VISUEL + "  <asset>", 1)
    # plateau FIXÉ au torse (pitch : plateau porté par le robot), sans ceinture ni sangles
    x = re.sub(r'(<body name="torso_link"[^>]*>)',
               lambda mo: mo.group(1) + "\n<!-- plateau porté (copie PC-simu) -->\n" + contenu("plateau.xml"),
               x, count=1)

    def decaler(mo):
        p = np.array(mo.group(2).split(), float) + delta
        return '%s pos="%.4f %.4f %.4f"' % (mo.group(1), *p)
    objets = re.sub(r'^(  <body name="\w+") pos="([^"]+)"', decaler, contenu("objets_medicaux.xml"), flags=re.M)
    x = x.replace("</worldbody>", "<!-- objets : objets/objets_medicaux.py -->\n" + objets + "\n"
                  + decor() + "\n  </worldbody>", 1)
    # ROBOT MOBILE : la base devient un corps mocap (déplacé par le script, sans
    # dynamique ; les bras restent physiques). Le robot réel ne roule pas (cassé).
    assert x.count('<body name="AGV_link" pos="0 0 0.116498">') == 1
    x = x.replace('<body name="AGV_link" pos="0 0 0.116498">', '<body name="AGV_link" pos="0 0 0.116498" mocap="true">')
    # PÂTE À MODELER : gérée par animation_mujoco/robot_mobile.py (objets recalés sur le
    # plateau à chaque pas, décollés quand la pince les saisit ou tire dessus). Pas de
    # soudure MuJoCo : son point d'ancrage au centre du plateau laissait pivoter les objets.
    SORTIE.write_text(x)

    # keyframe "repos" : bras au repos, pinces ouvertes, objets à leur place
    m = mujoco.MjModel.from_xml_path(str(SORTIE))
    q, u = m.qpos0.copy(), np.zeros(m.nu)
    for cote, s in (("left", 1), ("right", -1)):
        for art, v in REPOS.items():
            v = s * v if art in ("shoulder_roll", "shoulder_yaw", "wrist_roll", "wrist_yaw") else v
            q[m.jnt_qposadr[m.joint("%s_%s_joint" % (cote, art)).id]] = v
            u[m.actuator("%s_%s" % (cote, art)).id] = v
        for k in (1, 2):
            q[m.jnt_qposadr[m.joint("%s_dex1_finger_joint_%d" % (cote, k)).id]] = PINCE_OUVERTE
        u[m.actuator("%s_gripper" % cote).id] = PINCE_OUVERTE
    cle = ('  <keyframe>\n    <key name="repos" qpos="%s"\n         ctrl="%s"/>\n  </keyframe>\n'
           % (" ".join("%.6g" % v for v in q), " ".join("%.6g" % v for v in u)))
    debut, _, fin = x.rpartition("</mujoco>")
    SORTIE.write_text(debut + cle + "</mujoco>" + fin)
    m = mujoco.MjModel.from_xml_path(str(SORTIE))
    n_decor = sum(1 for i in range(m.ngeom) if not (m.geom_contype[i] or m.geom_conaffinity[i]) and m.geom_group[i] == 1)
    print("écrit %s : %d géoms dont %d de décor sans collision, %d corps" % (SORTIE, m.ngeom, n_decor, m.nbody))


if __name__ == "__main__":
    build()
