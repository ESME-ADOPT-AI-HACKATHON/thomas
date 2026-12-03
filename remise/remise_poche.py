"""Action « tenir la poche de perfusion », en physique MuJoCo.

Séquence (demande utilisateur 2026-12-03) :
  1. depuis la position actuelle du bras droit, trajectoire SANS COLLISION
     (remise/planif.py) jusqu'à la pose finale B2 (remise/pose_finale.json),
     pince qui s'ouvre en grand pendant la montée ;
  2. attente : le médecin glisse le bord plat de la poche entre les mors ;
  3. fermeture douce (force limitée à FORCE_POCHE) ;
  4. maintien : le bras reste en l'air, la perfusion en hauteur.
Le déclenchement vocal viendra plus tard : ici l'action se lance à la main.

    python3 ~/tars_med_ws/remise/remise_poche.py                 # viewer, départ = repos
    python3 ~/tars_med_ws/remise/remise_poche.py --depart alea   # départ au hasard
    MUJOCO_GL=egl python3 ~/tars_med_ws/remise/remise_poche.py --sans-ecran [--essais 10]
"""
import os
import sys
import time

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from planif import ART, SCENE, Planif, depart_aleatoire  # noqa: E402

VMAX = 0.8              # rad/s, vitesse articulaire maxi sur la trajectoire
T_MIN_SEG = 0.6         # s, durée mini d'un segment
T_ATTENTE = 1.5         # s, le médecin place la poche (plus tard : sur commande)
T_FERMETURE = 1.0       # s
T_MAINTIEN = 2.0        # s
PINCE_OUVERTE = 0.041   # consigne = écart / 2 (82 mm)
PINCE_SERREE = -0.03    # sur-fermeture : la force est alors limitée par forcerange
FORCE_POCHE = 15.0      # N, serrage doux (Dex1-1 : 5 à 120 N)

ARGS = sys.argv[1:]
SANS_ECRAN = "--sans-ecran" in ARGS


def arg(nom, defaut):
    return type(defaut)(ARGS[ARGS.index(nom) + 1]) if nom in ARGS else defaut


class Robot:
    def __init__(self):
        self.m = m = mujoco.MjModel.from_xml_path(str(SCENE))
        self.d = mujoco.MjData(m)
        self.act = np.array([m.actuator(f"right_{a}").id for a in ART])
        self.qadr = np.array([m.jnt_qposadr[m.joint(f"right_{a}_joint").id] for a in ART])
        self.dadr = np.array([m.jnt_dofadr[m.joint(f"right_{a}_joint").id] for a in ART])
        self.pince = m.actuator("right_gripper").id
        self.doigts = [m.jnt_qposadr[m.joint(f"right_dex1_finger_joint_{k}").id] for k in (1, 2)]
        self.tcp = m.site("right_tcp").id
        self.poignet = m.body("right_wrist_yaw_link").id
        self.objets = [b for b in range(m.nbody) if m.body_jntnum[b] and m.jnt_type[m.body_jntadr[b]] == 0]
        self.viewer = None
        self.images = []

    def reset(self, q_bras=None):
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, 0)
        if q_bras is not None:                     # départ imposé (téléporté)
            d.qpos[self.qadr] = q_bras
            d.ctrl[self.act] = q_bras
        mujoco.mj_forward(m, d)
        self.pos_objets0 = d.xpos[self.objets].copy()

    def contacts_bras(self):
        """Contacts du bras droit avec autre chose que lui-même."""
        m, d, out = self.m, self.d, set()
        for c in d.contact[:d.ncon]:
            b1, b2 = (m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
            for a, b in ((b1, b2), (b2, b1)):
                if a.startswith("right_") and not b.startswith("right_"):
                    out.add((a.replace("right_", ""), b))
        return out

    def pas(self, n=1):
        for _ in range(n):
            mujoco.mj_step(self.m, self.d)
            if self.viewer is not None:
                self.viewer.sync()
                retard = self.d.time - (time.time() - self.t_reel0)
                if retard > 0:
                    time.sleep(retard)

    def executer(self, chemin, journal=print):
        m, d = self.m, self.d
        dt = m.opt.timestep
        touches, err_max = set(), 0.0
        self.t_reel0 = time.time() - d.time
        g0 = float(d.ctrl[self.pince])
        # 1. trajectoire, pince qui s'ouvre pendant le premier segment
        journal("1. vers la pose finale : %d segment(s)" % (len(chemin) - 1))
        t_tot = 0.0
        for k, (a, b) in enumerate(zip(chemin[:-1], chemin[1:])):
            T = max(T_MIN_SEG, float(np.max(np.abs(b - a))) / VMAX * 1.5)
            n = int(T / dt)
            for i in range(n):
                s = (i + 1) / n
                s = s * s * (3 - 2 * s)           # départ / arrivée en douceur
                d.ctrl[self.act] = a + (b - a) * s
                if k == 0:
                    d.ctrl[self.pince] = g0 + (PINCE_OUVERTE - g0) * s
                self.pas()
                touches |= self.contacts_bras()
                err_max = max(err_max, float(np.max(np.abs(d.qpos[self.qadr] - d.ctrl[self.act]))))
            t_tot += T
        self.pas(int(0.5 / dt))                    # stabilisation
        self.capture()
        err_fin = float(np.linalg.norm(d.site_xpos[self.tcp] - self.tcp_cible))
        incl = self.inclinaison()
        journal("   arrivée en %.1f s ; écart TCP %.1f mm ; pince à %.1f° de la verticale ; "
                "retard maxi %.0f° ; ouverture %.0f mm" % (t_tot, err_fin * 1000, incl,
                                                          np.degrees(err_max), self.ouverture() * 1000))
        # 2. attente du médecin
        journal("2. attente : le médecin place la poche (%.1f s)" % T_ATTENTE)
        self.pas(int(T_ATTENTE / dt))
        # 3. fermeture douce, force limitée
        journal("3. fermeture douce (%.0f N maxi)" % FORCE_POCHE)
        m.actuator_forcerange[self.pince] = [-FORCE_POCHE, FORCE_POCHE]
        n = int(T_FERMETURE / dt)
        for i in range(n):
            d.ctrl[self.pince] = PINCE_OUVERTE + (PINCE_SERREE - PINCE_OUVERTE) * (i + 1) / n
            self.pas()
            touches |= self.contacts_bras()
        # 4. maintien
        journal("4. maintien, bras en l'air (%.1f s)" % T_MAINTIEN)
        self.pas(int(T_MAINTIEN / dt))
        self.capture()
        dep = float(np.max(np.linalg.norm(d.xpos[self.objets] - self.pos_objets0, axis=1)))
        bilan = dict(contacts=sorted(touches), ecart_tcp_mm=float(np.linalg.norm(d.site_xpos[self.tcp] - self.tcp_cible)) * 1000,
                     inclinaison_deg=self.inclinaison(), ouverture_mm=self.ouverture() * 1000,
                     deplacement_objets_mm=dep * 1000, duree_traj_s=t_tot, retard_max_deg=np.degrees(err_max))
        journal("   bilan : contacts %s ; écart TCP %.1f mm ; pince à %.1f° de la verticale ; "
                "pince fermée à %.1f mm ; objets du plateau déplacés de %.1f mm maxi"
                % (bilan["contacts"] or "aucun", bilan["ecart_tcp_mm"], bilan["inclinaison_deg"],
                   bilan["ouverture_mm"], bilan["deplacement_objets_mm"]))
        return bilan

    def inclinaison(self):
        """Angle entre les doigts (x local du poignet) et la verticale descendante."""
        x = self.d.xmat[self.poignet].reshape(3, 3)[:, 0]
        return float(np.degrees(np.arccos(np.clip(-x[2], -1, 1))))

    def ouverture(self):
        return float(sum(self.d.qpos[a] for a in self.doigts))

    def capture(self):
        if not SANS_ECRAN:
            return
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.1, -0.25, 1.0]
        cam.azimuth, cam.elevation, cam.distance = 200, -10, 2.0
        self.rendu.update_scene(self.d, cam)
        self.images.append(self.rendu.render())


def main():
    rob = Robot()
    pl = Planif()
    rng = np.random.default_rng(arg("--graine", 0))
    essais = arg("--essais", 1)
    if SANS_ECRAN:
        rob.rendu = mujoco.Renderer(rob.m, 480, 640)
    bilans = []
    for e in range(essais):
        if "--depart" in ARGS and arg("--depart", "repos") == "alea" or e > 0:
            q0 = depart_aleatoire(pl, rng)
        else:
            q0 = None
        rob.reset(q0)
        q_dep = rob.d.qpos[rob.qadr].copy()
        rob.tcp_cible = np.array(__import__("json").loads(
            open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "pose_finale.json")).read())["tcp"])
        print("\n=== essai %d : départ %s" % (e + 1, "repos" if q0 is None else np.round(np.degrees(q_dep))))
        chemin = pl.planifier(q_dep, verbeux=True)
        if chemin is None:
            print("   PLANIFICATION IMPOSSIBLE")
            bilans.append(None)
            continue
        rob.capture()
        if not SANS_ECRAN and rob.viewer is None:
            from mujoco import viewer as mjv
            rob.viewer = mjv.launch_passive(rob.m, rob.d)
            rob.viewer.cam.lookat[:] = [0.1, -0.25, 1.0]
            rob.viewer.cam.azimuth, rob.viewer.cam.elevation, rob.viewer.cam.distance = 200, -10, 2.2
        bilans.append(rob.executer(chemin))
    ok = [b for b in bilans if b and not b["contacts"] and b["inclinaison_deg"] < 3 and b["ecart_tcp_mm"] < 15]
    print("\nRÉSULTAT : %d / %d essais réussis (sans contact, pince < 3° de la verticale, TCP < 15 mm)" % (len(ok), essais))
    if SANS_ECRAN:
        from PIL import Image
        sortie = os.path.expanduser("~/tars_med_ws/debug/remise_poche.png")
        Image.fromarray(np.hstack(rob.images[:3])).save(sortie)
        print("image :", sortie, "(départ, arrivée pince ouverte, pince fermée)")
    elif rob.viewer is not None:
        print("Fenêtre MuJoCo : fermer pour quitter.")
        while rob.viewer.is_running():
            rob.pas()


if __name__ == "__main__":
    main()
