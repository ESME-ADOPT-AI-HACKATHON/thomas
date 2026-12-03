"""Triangles des sangles du plateau : interdisent aux bras de passer SOUS les sangles.

Le plateau est porté comme un plateau de vendeur de beignets : une sangle part du
haut de chaque épaule et arrive au coin avant extérieur du plateau. Le bras doit
passer par-dessus, jamais entre la sangle et le corps/plateau.
On modélise, de chaque côté, une plaque triangulaire fixe (4 mm d'épaisseur) :
    A = haut de l'épaule (départ de la sangle)
    B = coin AVANT extérieur du plateau, haut du rebord (arrivée de la sangle)
    C = coin ARRIÈRE extérieur du plateau, haut du rebord (contre le ventre)
Côté A-B = la sangle ; la plaque bouche tout l'espace dessous.

Les plaques sont des corps soudés à torso_link (comme le plateau) : elles bougent
avec le torse et ne touchent ni le torse ni le plateau. Elles entrent en collision
avec le bras (sauf épaule pitch/roll, où la sangle est attachée) et avec les objets.
Coordonnées dans le repère de torso_link, en mètres.

Utilisé par objets/objets_medicaux.py (scene/g1_tars_medical.xml, G1 PC-simu) et
par scene/build_scene_g1d.py (scene/scene_g1d_medicale.xml, G1-D base mobile).
"""
import re
import numpy as np

EPAISSEUR = 0.004
COULEUR = "1 0.45 0 0.35"            # orange translucide

# Plateau (scene/plateau.xml + config.PLATEAU) : centre (0.20, 0, -0.13) dans le torse,
# demi-intérieur 0.134 x 0.195, rebord 15 mm d'épaisseur et 30 mm de haut.
_PX, _PZ = 0.20, -0.13
_HX, _HY, _REB, _HREB = 0.134, 0.195, 0.015, 0.030
X_AV, X_AR = _PX + _HX + _REB, _PX - _HX - _REB          # 0.349 / 0.051
Y_EXT, Z_HAUT = _HY + _REB, _PZ + _HREB                  # 0.210 / -0.100

# Haut de l'épaule, côté cou (l'articulation shoulder_pitch est en (0.004, ±0.100, 0.248)).
# Réglé par balayage de poses (debug/sangles_bras_bloque.png) :
#  - x = +0.03 : au repos le bras pendant (x <= 0.02) reste juste derrière la plaque ;
#  - y = 0.07 (près du cou) : le haut du bras peut se lever devant / sur le côté sans
#    toucher ; avec y = 0.12 l'épaule elle-même heurtait la plaque dès qu'on levait le bras.
# Bloqué : avant-bras ou main qui passent sous la sangle (entre elle et le plateau).
EPAULE = (0.03, 0.07, 0.30)


def sommets(cote):
    s = 1 if cote == "gauche" else -1
    A = np.array([EPAULE[0], s * EPAULE[1], EPAULE[2]])
    B = np.array([X_AV, s * Y_EXT, Z_HAUT])
    C = np.array([X_AR, s * Y_EXT, Z_HAUT])
    return A, B, C


def prisme(A, B, C, e=EPAISSEUR):
    """6 sommets : le triangle décalé de ±e/2 selon sa normale (maillage convexe)."""
    n = np.cross(B - A, C - A)
    n = n / np.linalg.norm(n) * e / 2
    return [p + n for p in (A, B, C)] + [p - n for p in (A, B, C)]


def inserer(xml):
    """Ajoute les 2 plaques à un g1_tars*.xml (texte) et renvoie le texte modifié."""
    assets, corps, excl = [], [], []
    for cote, side in (("gauche", "left"), ("droite", "right")):
        V = prisme(*sommets(cote))
        assets.append('    <mesh name="sangle_%s" vertex="%s"/>' % (
            cote, " ".join("%.5f" % c for v in V for c in v)))
        corps.append(
            '            <body name="sangle_%s">\n'
            '              <geom name="sangle_%s" type="mesh" mesh="sangle_%s" rgba="%s"\n'
            '                    contype="1" conaffinity="1" group="0" density="0"/>\n'
            '            </body>' % (cote, cote, cote, COULEUR))
        for b in ("shoulder_pitch_link", "shoulder_roll_link"):
            excl.append('    <exclude body1="sangle_%s" body2="%s_%s"/>' % (cote, side, b))
    xml = xml.replace("</asset>", "\n".join(assets) + "\n  </asset>", 1)
    # <body name="torso_link"> (PC-simu) ou <body name="torso_link" pos=... > (G1-D)
    xml = re.sub(r'(<body name="torso_link"[^>]*>)',
                 lambda mo: mo.group(1) + "\n            <!-- sangles : scene/sangles.py -->\n"
                 + "\n".join(corps), xml, count=1)
    bloc = "\n".join(excl)
    if "<contact>" in xml:
        xml = xml.replace("<contact>", "<contact>\n" + bloc, 1)
    else:
        xml = xml.replace("</mujoco>", "  <contact>\n%s\n  </contact>\n</mujoco>" % bloc, 1)
    return xml
