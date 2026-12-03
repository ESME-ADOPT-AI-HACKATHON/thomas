"""Démo en temps réel des sangles : les deux bras essaient, en boucle,
  1) de passer PAR-DESSUS la sangle (écarter, lever, ramener devant) -> libre
  2) de passer SOUS la sangle (lever le bras devant, coude plié)       -> bloqués
Physique réelle (actionneurs de position de l'équipe). La plaque devient ROUGE quand
un bras la touche ; les points de contact sont affichés.
ABANDONNÉ le 2026-12-03 (sangles refusées, plateau posé sur une table) : gardé pour mémoire.
Robot : G1-D sur base mobile (scene_g1d_sangles.xml, torse fixe). Option
--g1-pcsimu : ancien G1 à jambes de PC-simu (tenu par un harnais, taille figée).

Lancement depuis le terminal Ubuntu (fenêtre MuJoCo via WSLg) :
    python3 ~/tars_med_ws/scene/demo_sangles.py
Sans écran (vérif + image dans debug/) :
    MUJOCO_GL=egl python3 ~/tars_med_ws/scene/demo_sangles.py --sans-ecran
"""
import os, sys, time
import numpy as np
import mujoco

ICI = os.path.dirname(os.path.abspath(__file__))
SANS_ECRAN = "--sans-ecran" in sys.argv

# G1-D sur base mobile (scène principale) ; --g1-pcsimu = ancien G1 à jambes de PC-simu
# (la scène principale n'a plus de sangles depuis le 2026-12-03 : plateau sur une table)
SCENE = "scene_medicale.xml" if "--g1-pcsimu" in sys.argv else "scene_g1d_sangles.xml"
m = mujoco.MjModel.from_xml_path(os.path.join(ICI, SCENE))
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)

# La base est tenue par le harnais de la scène (weld). On fige en plus la taille
# (waist) pour que le torse, donc le plateau, ne bascule pas quand un bras pousse
# sur la sangle. (Figer aussi la base enfonçait les pieds dans le sol et
# bloquait le solveur : ne pas le faire.)
FIGES = [(m.jnt_qposadr[j], m.jnt_dofadr[j], 1, 1) for j in range(m.njnt) if "waist" in m.joint(j).name]
q_figes = {a: d.qpos[a:a + n].copy() for a, _, n, _ in FIGES}

SANGLES = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "sangle_" + c) for c in ("gauche", "droite")]
RGBA_NORMAL = m.geom_rgba[SANGLES[0]].copy()
RGBA_TOUCHE = np.array([1.0, 0.0, 0.0, 0.7])

ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")
def actionneur(c, a):           # G1-D : "left_elbow" ; PC-simu : "left_elbow_joint"
    i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "%s_%s" % (c, a))
    return i if i >= 0 else mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "%s_%s_joint" % (c, a))


act = {(c, a): actionneur(c, a) for c in ("left", "right") for a in ART}
repos = {k: float(d.ctrl[i]) for k, i in act.items()}

# Démonstrations : (titre, résultat attendu, suite de poses).
# Pose = écarts au repos pour le bras gauche (roll et yaw inversés pour le droit).
LEVE_DESSUS = dict(shoulder_pitch=-1.6, elbow=-0.8)
DEMOS = [
    ("PAR-DESSUS la sangle : écarter, lever, ramener devant", "libre",
     [dict(shoulder_roll=0.8), dict(shoulder_roll=0.8, shoulder_pitch=-1.6, elbow=-0.8),
      LEVE_DESSUS, dict(shoulder_roll=0.8, shoulder_pitch=-1.6, elbow=-0.8), dict(shoulder_roll=0.8), {}]),
    ("SOUS la sangle : lever le bras devant, coude plié", "bloqué",
     [dict(shoulder_pitch=-0.8), {}]),
    ("SOUS la sangle : main vers le centre du plateau", "bloqué",
     [dict(shoulder_pitch=-0.5, shoulder_roll=-0.2, shoulder_yaw=-0.8, elbow=0.6), {}]),
]
T_MOUV, T_TENUE = 2.0, 1.0                 # secondes par pose : aller, puis tenir


def consigne(delta):
    c = {}
    for (cote, a), v in repos.items():
        s = -1 if (cote == "right" and a in ("shoulder_roll", "shoulder_yaw")) else 1
        c[cote, a] = v + s * delta.get(a, 0.0)
    return c


def contacts_bras_sangles():
    touches = set()
    for c in d.contact[:d.ncon]:
        for g in SANGLES:
            if g in (c.geom1, c.geom2):
                b = m.body(m.geom_bodyid[c.geom2 if c.geom1 == g else c.geom1]).name
                if b.startswith(("left_", "right_")):
                    touches.add(b.replace("left_", "").replace("right_", ""))
    return touches


def pas(c0, c1, t):
    a = min(t / T_MOUV, 1.0)
    a = a * a * (3 - 2 * a)                # départ/arrivée en douceur
    for k, i in act.items():
        d.ctrl[i] = c0[k] + a * (c1[k] - c0[k])
    mujoco.mj_step(m, d)
    for qa, va, nq, nv in FIGES:
        d.qpos[qa:qa + nq] = q_figes[qa]
        d.qvel[va:va + nv] = 0
    touches = contacts_bras_sangles()
    for g in SANGLES:
        m.geom_rgba[g] = RGBA_TOUCHE if touches else RGBA_NORMAL
    return touches


def ecart_consigne():
    """Plus grand écart (degrés) entre consigne et position réelle des articulations du bras."""
    return max(abs(d.ctrl[i] - d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]]) for i in act.values()) * 57.3


def jouer(viewer=None, tours=None):
    prec = consigne({})
    n = 0
    while tours is None or n < tours:
        for titre, attendu, poses in DEMOS:
            print("\n>>", titre, "(attendu :", attendu + ")")
            vus, ecart_max = set(), 0.0
            for delta in poses:
                cible = consigne(delta)
                t, debut = 0.0, time.time()
                vus_pose = set()
                while t < T_MOUV + T_TENUE:
                    if viewer is not None and not viewer.is_running():
                        return
                    vus_pose |= pas(prec, cible, t)
                    t += m.opt.timestep
                    if viewer is not None:
                        viewer.sync()
                        retard = t - (time.time() - debut)
                        if retard > 0:
                            time.sleep(retard)
                ecart_max = max(ecart_max, ecart_consigne())
                vus |= vus_pose
                if "-v" in sys.argv:
                    print("   pose %s : %s, écart %.0f°" % (delta or "repos", sorted(vus_pose) or "libre", ecart_consigne()))
                if SANS_ECRAN and delta is poses[len(poses) // 2 - 1 if len(poses) > 2 else 0]:
                    images.append(rendu())
                prec = cible
            resultat = ("BLOQUÉ (contact : %s)" % ", ".join(sorted(vus))) if vus else "libre"
            print("   résultat :", resultat, "| retard max sur la consigne : %.0f°" % ecart_max)
        n += 1


if SANS_ECRAN:
    from PIL import Image
    r = mujoco.Renderer(m, 480, 640)
    images = []

    def rendu():
        cam = mujoco.MjvCamera()
        cam.lookat[:] = d.xpos[mujoco.mj_name2id(m, 1, "torso_link")] + [0.15, 0, 0]
        cam.azimuth, cam.elevation, cam.distance = 150, -20, 1.6
        r.update_scene(d, cam)
        return r.render()

    jouer(tours=1)
    sortie = os.path.expanduser("~/tars_med_ws/debug/demo_sangles.png")
    Image.fromarray(np.hstack(images)).save(sortie)
    print("\nimage :", sortie)
else:
    from mujoco import viewer as mjviewer
    with mjviewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = d.xpos[mujoco.mj_name2id(m, 1, "torso_link")] + [0.15, 0, 0]
        v.cam.azimuth, v.cam.elevation, v.cam.distance = 150, -20, 1.8
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        print("Démo des sangles en boucle : fermer la fenêtre pour arrêter.")
        jouer(viewer=v)
