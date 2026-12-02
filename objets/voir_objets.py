"""Vérifie les objets médicaux SANS le robot : plateau.xml + objets_medicaux.xml.

    python3 voir_objets.py              2 s de physique, bilan par objet, images PNG
    python3 voir_objets.py --vue        ouvre le viewer MuJoCo

Le plateau est fixe ici (pas de torse) : on teste que chaque objet tient dans
sa case, à plat, sans basculer ni toucher une cloison au départ.
Images : ~/tars_med_ws/debug/objets_medicaux.png (+ un gros plan par objet modélisé).
"""
import json
import os
import pathlib
import re
import sys

import numpy as np

if "--vue" not in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco

from objets_medicaux import ICI, OBJETS_MED   # ICI = dossier PC-simu

sys.path.insert(0, str(ICI))
import config as C                            # config.py de PC-simu

DEBUG = pathlib.Path(os.path.expanduser("~/tars_med_ws/debug"))


def interieur(fichier):
    return re.search(r"<mujoco[^>]*>(.*)</mujoco>", (ICI / fichier).read_text(), re.S).group(1)


def pose_torse():
    """Position du torse déduite d'un cylindre de test d'objets.xml et de son site."""
    cases = json.load(open(ICI / "cases.json"))["cases"]
    s = (ICI / "objets.xml").read_text()
    nom, pos, hh = re.search(r'body name="(\w+)" pos="([^"]+)">.*?size="\S+ (\S+)"', s, re.S).groups()
    pos, hh = np.array(pos.split(), float), float(hh)
    k = next(k for k, c in cases.items() if c["nom"] == nom)
    sx, sy = cases[k]["centre_plateau"]
    fond = pos[2] - hh - 0.001
    px, py, pz = C.PLATEAU["pos"]
    return np.array([pos[0] - sx - px, pos[1] - sy - py, fond - pz])


def modele():
    t = pose_torse()
    xml = f"""<mujoco model="verif_objets">
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="1600" offheight="1000"/>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <statistic center="{t[0] + 0.2} 0 {t[2] - 0.1}" extent="0.6"/>
  <worldbody>
    <light pos="0 0 2.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" rgba="0.3 0.35 0.4 1"/>
    <body name="torse_ref" pos="{t[0]:.4f} {t[1]:.4f} {t[2]:.4f}">{interieur('plateau.xml')}</body>
    {interieur('objets_medicaux.xml')}
  </worldbody>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def bilan(m, d, depart):
    print("%-22s %10s %12s %8s" % ("objet", "dépl. mm", "inclin. deg", "contacts"))
    ok = True
    for i in range(m.nbody):
        n = m.body(i).name
        if n not in depart:
            continue
        p0, R0 = depart[n]
        dep = np.linalg.norm(d.xpos[i] - p0) * 1000
        R = d.xmat[i].reshape(3, 3) @ R0.T
        ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
        nc = sum(1 for c in d.contact[:d.ncon] if i in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]))
        flag = "" if dep < 5 and ang < 3 else "  <-- A VERIFIER"
        ok &= not flag
        print("%-22s %10.1f %12.1f %8d%s" % (n + ("*" if n in OBJETS_MED else ""), dep, ang, nc, flag))
    print("(* = objet modélisé, sinon cylindre de test)")
    return ok


def images(m, d):
    from PIL import Image
    r = mujoco.Renderer(m, 1000, 1600)
    opt = mujoco.MjvOption(); opt.sitegroup[:] = 1
    plat = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "plateau")]
    vues = []
    for az, el, dist in ((180, -89.9, 0.75), (200, -40, 0.85)):
        cam = mujoco.MjvCamera(); cam.lookat[:] = plat + [0, 0, 0.03]
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam, opt); vues.append(r.render())
    DEBUG.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.hstack(vues)).resize((1600, 500)).save(DEBUG / "objets_medicaux.png")
    print("image :", DEBUG / "objets_medicaux.png")
    for nom in OBJETS_MED:
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nom)
        gros = []
        # dessus, de face (depuis l'avant du plateau, +x), en biais
        for az, el, dist in ((90, -89.9, 0.30), (180, -15, 0.22), (150, -40, 0.22)):
            cam = mujoco.MjvCamera(); cam.lookat[:] = d.xpos[b]
            cam.azimuth, cam.elevation, cam.distance = az, el, dist
            r.update_scene(d, cam, opt); gros.append(r.render())
        f = DEBUG / ("objet_%s.png" % nom)
        Image.fromarray(np.hstack(gros)).resize((2400, 500)).save(f)
        print("image :", f)


def main():
    m = modele()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    if "--vue" in sys.argv:
        from mujoco import viewer
        viewer.launch(m, d)
        return
    print("chargé : %d corps, %d geoms, contacts au départ : %d" % (m.nbody, m.ngeom, d.ncon))
    for c in d.contact[:d.ncon]:
        n1, n2 = m.geom(c.geom1).name, m.geom(c.geom2).name
        if c.dist < -0.0005:
            print("  interpénétration au départ : %s / %s (%.1f mm)" % (n1, n2, c.dist * 1000))
    depart = {m.body(i).name: (d.xpos[i].copy(), d.xmat[i].reshape(3, 3).copy())
              for i in range(m.nbody) if m.body_jntnum[i]}
    for _ in range(1000):
        mujoco.mj_step(m, d)
    ok = bilan(m, d, depart)
    images(m, d)
    print("RESULTAT :", "OK" if ok else "A VERIFIER")


if __name__ == "__main__":
    main()
