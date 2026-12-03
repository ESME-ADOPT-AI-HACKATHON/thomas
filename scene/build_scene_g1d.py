"""Scène PRINCIPALE : G1-D sur base mobile + plateau + ceinture + sangles + objets.

GÉNÈRE scene/scene_g1d_medicale.xml (fichier autonome, à ne pas éditer à la main) depuis :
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
SORTIE = ICI / "scene_g1d_medicale.xml"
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


def build():
    m0 = mujoco.MjModel.from_xml_path(str(MODELE))
    d0 = mujoco.MjData(m0)
    mujoco.mj_forward(m0, d0)
    t = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
    assert np.allclose(d0.xquat[t], [1, 0, 0, 0], atol=1e-4), "torse du G1-D tourné : recalage à revoir"
    torse = d0.xpos[t].copy()
    delta = torse - TORSE_PCSIMU

    g = MODELE.read_text()
    g = g.replace('meshdir="meshes"', 'meshdir="../models/meshes"')
    g = g.replace('<mujoco model="g1_dex1">', '<mujoco model="g1d_medical">')
    g = re.sub(r"\A(<!--.*?-->)", "<!-- GÉNÉRÉ par scene/build_scene_g1d.py : ne pas éditer à la main. -->", g, 1, re.S)

    plateau = contenu("plateau.xml")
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
    SORTIE.write_text(g)

    # keyframe "repos" : bras au repos, pinces ouvertes, objets à leur place
    m = mujoco.MjModel.from_xml_path(str(SORTIE))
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
    SORTIE.write_text(debut + cle + "</mujoco>" + fin)
    print("écrit %s (torse G1-D en %s, objets décalés de %s)" % (SORTIE, torse.round(4), delta.round(4)))


if __name__ == "__main__":
    build()
