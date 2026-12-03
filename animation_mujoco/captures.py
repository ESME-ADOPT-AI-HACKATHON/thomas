"""Captures de contrôle de la scène d'animation (une image par caméra nommée).

    MUJOCO_GL=egl python3 ~/tars_med_ws/animation_mujoco/captures.py [secondes]
écrit debug/animation_<camera>.png et debug/animation_planche.png (toutes les vues).
"""
import pathlib
import sys
import time

import mujoco
import numpy as np
from PIL import Image

ICI = pathlib.Path(__file__).resolve().parent
SCENE = ICI / "scene_animation.xml"
DEBUG = ICI.parent / "debug"
L, H = 1280, 720


def main():
    t_sim = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    libres = [b for b in range(m.nbody) if m.body_jntnum[b] and m.jnt_type[m.body_jntadr[b]] == 0]
    p0 = d.xpos[libres].copy()
    t0 = time.time()
    while d.time < t_sim:
        mujoco.mj_step(m, d)
    dt_reel = time.time() - t0
    dep = np.linalg.norm(d.xpos[libres] - p0, axis=1)
    print("%.1f s simulées en %.2f s (x%.1f temps réel) ; objets déplacés de %.1f mm maxi (%s)"
          % (t_sim, dt_reel, t_sim / dt_reel, dep.max() * 1000, m.body(libres[int(dep.argmax())]).name))
    r = mujoco.Renderer(m, H, L)
    images = []
    for c in range(m.ncam):
        nom = m.camera(c).name
        r.update_scene(d, camera=nom)
        img = r.render()
        Image.fromarray(img).save(DEBUG / ("animation_%s.png" % nom))
        images.append(img)
    petites = [np.asarray(Image.fromarray(i).resize((L // 2, H // 2))) for i in images]
    while len(petites) % 2:
        petites.append(np.zeros_like(petites[0]))
    planche = np.vstack([np.hstack(petites[k:k + 2]) for k in range(0, len(petites), 2)])
    Image.fromarray(planche).save(DEBUG / "animation_planche.png")
    print("images :", ", ".join("debug/animation_%s.png" % m.camera(c).name for c in range(m.ncam)),
          "+ debug/animation_planche.png")


if __name__ == "__main__":
    main()
