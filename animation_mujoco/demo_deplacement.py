"""Démo / test du robot mobile : il sort de la tente et roule jusqu'aux soldats, plateau
chargé (objets collés à la pâte à modeler).

    python3 ~/tars_med_ws/animation_mujoco/demo_deplacement.py                 # viewer
    MUJOCO_GL=egl python3 ~/tars_med_ws/animation_mujoco/demo_deplacement.py --sans-ecran
        -> debug/animation_deplacement.mp4 + debug/animation_deplacement.png + bilan
    ... --test-arrachement   # en plus : tire sur la seringue (3 N : reste, 15 N : se décolle)
"""
import pathlib
import sys
import time

import mujoco
import numpy as np

ICI = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ICI))
from robot_mobile import RobotMobile, Trajet  # noqa: E402

SCENE = ICI / "scene_animation.xml"
DEBUG = ICI.parent / "debug"
ARGS = sys.argv[1:]
SANS_ECRAN = "--sans-ecran" in ARGS

# trajet : dans la tente -> sortie -> derrière les soldats (provisoire : la place
# d'arrêt exacte sera fixée avec la position du soldat B, étape 3)
DEPART = (-2.6, 0.3)
POINTS = [DEPART, (-1.0, 0.3), (0.9, -0.15)]
CAP_FINAL = 0.0
FPS, L, H = 30, 960, 540


def test_arrachement(rm, m, d):
    """Force verticale sur la seringue : 3 N doit tenir, 15 N doit l'arracher."""
    b = m.body("seringue").id
    res = {}
    for F in (3.0, 15.0):
        d.xfrc_applied[b] = [0, 0, F, 0, 0, 0]
        t0 = d.time
        while d.time - t0 < 0.3 and "seringue" in rm.colles:
            rm.pas()
        res[F] = "seringue" not in rm.colles
        d.xfrc_applied[b] = 0
    for _ in range(int(0.5 / m.opt.timestep)):      # elle retombe dans sa case
        rm.pas()
    print("test arrachement : 3 N -> %s ; 15 N -> %s"
          % ("décollée (ERREUR)" if res[3.0] else "reste collée (ok)",
             "décollée (ok)" if res[15.0] else "reste collée (ERREUR)"))
    rm.coller("seringue")
    print("   seringue recollée")
    return (not res[3.0]) and res[15.0]


def main():
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)
    rm = RobotMobile(m, d)
    traj = Trajet(POINTS, cap_final=CAP_FINAL)
    rm.reinitialiser(traj(0.0))
    print("trajet : %.1f s, %d mouvements, arrivée %s" % (traj.duree, len(traj.mvts), np.round(traj.fin, 2)))

    images, video = [], None
    if SANS_ECRAN:
        import cv2
        rendu = mujoco.Renderer(m, H, L)
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = 115, -20, 4.6
        video = cv2.VideoWriter(str(DEBUG / "animation_deplacement.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (L, H))

        def filmer():
            x, y, _ = rm.pose
            cam.lookat[:] = (x * 0.6 + 0.6, y * 0.6, 0.8)          # suit le robot en douceur
            rendu.update_scene(d, cam)
            img = rendu.render()
            video.write(img[:, :, ::-1])
            return img
    else:
        from mujoco import viewer as mjv
        v = mjv.launch_passive(m, d)
        v.cam.azimuth, v.cam.elevation, v.cam.distance = 115, -20, 4.8
        v.cam.lookat[:] = (0.0, 0.0, 0.8)

    ecart_max, t0_reel, prochaine = 0.0, time.time(), 0.0
    instants = (0.0, traj.duree * 0.45, traj.duree + 0.5)
    while d.time < traj.duree + 1.0:
        rm.pas(traj(d.time))
        ecart_max = max([ecart_max, *rm.ecarts_objets().values()])
        if SANS_ECRAN:
            if d.time >= prochaine:
                img = filmer()
                prochaine += 1.0 / FPS
                n_img = int(round(prochaine * FPS))
                if n_img % FPS == 0:                     # avancement, 1 ligne par seconde de vidéo
                    print("   vidéo : %4.1f / %.1f s simulées, %d images, %.0f s écoulées"
                          % (d.time, traj.duree + 1.0, n_img, time.time() - t0_reel), flush=True)
                if len(images) < len(instants) and d.time >= instants[len(images)]:
                    images.append(img)
        else:
            v.sync()
            r = d.time - (time.time() - t0_reel)
            if r > 0:
                time.sleep(r)
            if not v.is_running():
                return
    ok_arr = test_arrachement(rm, m, d) if "--test-arrachement" in ARGS else None
    print("bilan : objets à %.2f mm maxi de leur place pendant le trajet ; décollages : %s"
          % (ecart_max * 1000, rm.journal or "aucun"))
    if SANS_ECRAN:
        video.release()
        from PIL import Image
        Image.fromarray(np.hstack(images)).save(DEBUG / "animation_deplacement.png")
        print("vidéo : debug/animation_deplacement.mp4 ; images : debug/animation_deplacement.png")
    else:
        print("Fenêtre MuJoCo : fermer pour quitter.")
        while v.is_running():
            rm.pas()
            v.sync()
            time.sleep(m.opt.timestep)
    return ok_arr


if __name__ == "__main__":
    main()
