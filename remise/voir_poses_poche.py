"""Choisit 3 poses sur le front de Pareto de pose_poche.py et les dessine.

    A = la plus haute, C = la plus écartée du corps, B = meilleur compromis
    (somme des deux critères normalisés). Images : debug/pose_poche_{A,B,C}.png
    (vue de dos, comme le schéma, + vue de face) et debug/poses_poche.png (les 3).

    MUJOCO_GL=egl python3 ~/tars_med_ws/remise/voir_poses_poche.py
"""
import json
import os
import pathlib

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image, ImageDraw

W = pathlib.Path(os.path.expanduser("~/tars_med_ws"))
m = mujoco.MjModel.from_xml_path(str(W / "scene" / "scene_g1d_medicale.xml"))
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
Q_REPOS = d.qpos.copy()
QADR = [m.jnt_qposadr[m.joint("right_%s_joint" % a).id] for a in
        ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
DOIGTS = [m.jnt_qposadr[m.joint("right_dex1_finger_joint_%d" % k).id] for k in (1, 2)]

front = json.loads((W / "remise" / "poses_poche.json").read_text())["front"]
h = np.array([a["hauteur_sol"] for a in front])
e = np.array([a["ecart_torse"] for a in front])
score = (h - h.min()) / max(1e-9, np.ptp(h)) + (e - e.min()) / max(1e-9, np.ptp(e))
choix = {"A": front[int(np.argmax(h))], "B": front[int(np.argmax(score))], "C": front[int(np.argmax(e))]}

r = mujoco.Renderer(m, 480, 640)
toutes = []
for nom, a in choix.items():
    d.qpos[:] = Q_REPOS
    d.qpos[QADR] = a["q"]
    for k in DOIGTS:
        d.qpos[k] = 0.041
    mujoco.mj_forward(m, d)
    vues = []
    for az, titre in ((0, "vue de dos"), (180, "vue de face")):
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.05, -0.25, 1.05]
        cam.azimuth, cam.elevation, cam.distance = az, -10, 2.3
        r.update_scene(d, cam)
        im = Image.fromarray(r.render())
        ImageDraw.Draw(im).text((10, 10), "%s - %s : main a %.2f m du sol, %.2f m du torse, jeu %.0f mm"
                                % (nom, titre, a["hauteur_sol"], a["ecart_torse"], a["jeu_mm"]), fill=(0, 0, 0))
        vues.append(np.array(im))
    img = np.hstack(vues)
    Image.fromarray(img).save(W / "debug" / ("pose_poche_%s.png" % nom))
    toutes.append(img)
    print("%s : tcp %s, hauteur %.2f m, écart %.2f m, jeu %.0f mm, q = %s"
          % (nom, a["tcp"], a["hauteur_sol"], a["ecart_torse"], a["jeu_mm"], np.round(np.degrees(a["q"]), 0)))
Image.fromarray(np.vstack(toutes)).save(W / "debug" / "poses_poche.png")
print("images : debug/poses_poche.png, debug/pose_poche_{A,B,C}.png")
