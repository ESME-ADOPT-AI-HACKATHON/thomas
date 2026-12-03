"""Scène PRINCIPALE : G1-D sur base mobile + plateau POSÉ SUR UNE TABLE + objets.

GÉNÈRE (fichiers autonomes, à ne pas éditer à la main) :
  scene/scene_g1d_medicale.xml  plateau sur une table devant le robot, sans sangles
                                (décision organisation du hackathon, 2026-12-03)
  scene/scene_g1d_sangles.xml   ancienne version : plateau porté (ceinture + sangles)
depuis :
  - models/g1_dex1.xml        robot G1-D + Dex1-1 (généré par models/build_g1_dex1.py)
  - scene/plateau.xml          plateau 9 cases  } copies de PC-simu, fixées sur torso_link
  - scene/ceinture.xml         ceinture         } comme dans la scène de l'équipe
  - scene/sangles.py           triangles des sangles
  - scene/objets_medicaux.xml  objets (généré par objets/objets_medicaux.py, positions
                               calculées pour le torse du G1 de PC-simu -> recalées ici)

Le torse du G1-D a la même géométrie (épaules) que celui du G1 de PC-simu : tout ce qui
est exprimé dans le repère torso_link se réutilise tel quel. Seule la position du torse
dans le monde change (base mobile + colonne), on décale donc les objets libres.

Lancé automatiquement par objets/objets_medicaux.py ; ou seul :
    python3 ~/tars_med_ws/scene/build_scene_g1d.py
"""
import pathlib
import re
import sys

import mujoco
import numpy as np

ICI = pathlib.Path(__file__).resolve().parent
MODELE = ICI.parent / "models" / "g1_dex1.xml"
SORTIE = ICI / "scene_g1d_medicale.xml"            # principale : plateau sur une table
SORTIE_SANGLES = ICI / "scene_g1d_sangles.xml"     # ancienne : plateau porté (ceinture + sangles)
sys.path.insert(0, str(ICI))
import sangles  # noqa: E402

# Repère torso_link du G1 de PC-simu à la keyframe "stand" (monde), sans rotation.
TORSE_PCSIMU = np.array([-0.00396, 0.0, 0.834])
# Ceinture : dans PC-simu elle est sur le pelvis ; même position, exprimée dans le torse.
CEINTURE_TORSE = (-0.141, 0.0, -0.029)
# Pose de repos des bras = keyframe "stand" de PC-simu (bras le long du corps, coude plié).
REPOS = {"shoulder_pitch": 0.2, "shoulder_roll": 0.2, "shoulder_yaw": 0.0, "elbow": 1.28,
         "wrist_roll": 0.0, "wrist_pitch": 0.0, "wrist_yaw": 0.0}
PINCE_OUVERTE = 0.041


def contenu(fichier):
    """Ce qu'il y a entre <mujoco ...> et </mujoco>."""
    s = (ICI / fichier).read_text()
    return re.search(r"<mujoco[^>]*>(.*)</mujoco>", s, re.S).group(1).strip("\n")


def table_xml(torse):
    """Table sous le plateau (2026-12-03 : sangles refusées par l'organisation, le plateau
    est posé sur une table devant le robot). Plateau au même endroit qu'avant par rapport
    au torse : dessus de table = dessous du plateau. Plateau 0.298 x 0.42 m ; la table
    déborde vers l'avant (côté médecin) et sur les côtés ; pieds hors de la base mobile."""
    z = torse[2] + PLATEAU_TORSE[2] - 0.010            # dessous du fond du plateau
    # bord arrière DEVANT les pinces au repos et la colonne du robot (le plateau
    # dépasse de ~6 cm côté robot), bord avant 45 cm devant le centre du plateau
    x0, x1 = torse[0] + PLATEAU_TORSE[0] - 0.09, torse[0] + PLATEAU_TORSE[0] + 0.45
    hy, ep = 0.40, 0.03
    L = ['    <body name="table" pos="0 0 0">',
         '      <geom name="table_dessus" type="box" size="%.4f %.4f %.4f" pos="%.4f 0 %.4f" rgba="0.55 0.42 0.30 1"/>'
         % ((x1 - x0) / 2, hy, ep / 2, (x0 + x1) / 2, z - ep / 2)]
    h = (z - ep) / 2
    for k, (x, y) in enumerate(((x1 - 0.03, hy - 0.03), (x1 - 0.03, -hy + 0.03),
                                (x0 + 0.03, hy - 0.03), (x0 + 0.03, -hy + 0.03))):
        L.append('      <geom name="table_pied_%d" type="box" size="0.02 0.02 %.4f" pos="%.4f %.4f %.4f" rgba="0.45 0.34 0.24 1"/>'
                 % (k, h, x, y, h))
    return "\n".join(L + ["    </body>"])


PLATEAU_TORSE = (0.2, 0.0, -0.13)                     # = plateau.xml, cases.json


def build():
    m0 = mujoco.MjModel.from_xml_path(str(MODELE))
    d0 = mujoco.MjData(m0)
    mujoco.mj_forward(m0, d0)
    t = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
    assert np.allclose(d0.xquat[t], [1, 0, 0, 0], atol=1e-4), "torse du G1-D tourné : recalage à revoir"
    torse = d0.xpos[t].copy()
    for sortie, variante in ((SORTIE, "table"), (SORTIE_SANGLES, "sangles")):
        ecrire(sortie, variante, torse)


def ecrire(sortie, variante, torse):
    delta = torse - TORSE_PCSIMU
    g = MODELE.read_text()
    g = g.replace('meshdir="meshes"', 'meshdir="../models/meshes"')
    g = g.replace('<mujoco model="g1_dex1">', '<mujoco model="g1d_medical">')
    g = re.sub(r"\A(<!--.*?-->)", "<!-- GÉNÉRÉ par scene/build_scene_g1d.py : ne pas éditer à la main. -->", g, 1, re.S)

    plateau = contenu("plateau.xml")
    if variante == "table":
        # plateau posé sur une table (corps fixe du monde, même place qu'avant), sans
        # ceinture ni sangles
        assert 'pos="%.1f %.1f %.2f"' % PLATEAU_TORSE in plateau.replace("0.0 ", "0.0 ")
        g = g.replace("</worldbody>", "<!-- table + plateau (copie PC-simu) -->\n"
                      + table_xml(torse) + '\n    <body name="support_plateau" pos="%.5f %.5f %.5f">\n'
                      % tuple(torse) + plateau + "\n    </body>\n  </worldbody>", 1)
    else:
        ceinture = re.sub(r'(<body name="ceinture") pos="[^"]*"',
                          r'\1 pos="%.4f %.4f %.4f"' % CEINTURE_TORSE, contenu("ceinture.xml"))
        g = re.sub(r'(<body name="torso_link"[^>]*>)',
                   lambda mo: mo.group(1) + "\n<!-- plateau + ceinture : copies de PC-simu -->\n"
                   + plateau + "\n" + ceinture, g, count=1)
        g = sangles.inserer(g)

    def decaler(mo):
        p = np.array(mo.group(2).split(), float) + delta
        return '%s pos="%.4f %.4f %.4f"' % (mo.group(1), *p)
    objets = re.sub(r'^(  <body name="\w+") pos="([^"]+)"', decaler,
                    contenu("objets_medicaux.xml"), flags=re.M)
    g = g.replace("</worldbody>", "<!-- objets : objets/objets_medicaux.py -->\n"
                  + objets + "\n  </worldbody>", 1)
    sortie.write_text(g)

    # keyframe "repos" : bras au repos, pinces ouvertes, objets à leur place
    m = mujoco.MjModel.from_xml_path(str(sortie))
    q = m.qpos0.copy()
    u = np.zeros(m.nu)
    for cote, s in (("left", 1), ("right", -1)):
        for art, v in REPOS.items():
            v = s * v if art in ("shoulder_roll", "shoulder_yaw", "wrist_roll", "wrist_yaw") else v
            q[m.jnt_qposadr[m.joint("%s_%s_joint" % (cote, art)).id]] = v
            u[m.actuator("%s_%s" % (cote, art)).id] = v
        for k in (1, 2):
            q[m.jnt_qposadr[m.joint("%s_dex1_finger_joint_%d" % (cote, k)).id]] = PINCE_OUVERTE
        u[m.actuator("%s_gripper" % cote).id] = PINCE_OUVERTE
    cle = ('  <keyframe>\n    <key name="repos" qpos="%s"\n         ctrl="%s"/>\n  </keyframe>\n'
           % (" ".join("%.6g" % x for x in q), " ".join("%.6g" % x for x in u)))
    debut, _, fin = g.rpartition("</mujoco>")
    sortie.write_text(debut + cle + "</mujoco>" + fin)
    print("écrit %s [%s] (torse G1-D en %s, objets décalés de %s)" % (sortie, variante, torse.round(4), delta.round(4)))


if __name__ == "__main__":
    build()
