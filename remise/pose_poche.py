"""Recherche de la pose finale « tenir la poche de perfusion » du bras droit.

Contraintes (demande utilisateur 2026-12-03) :
  - pince droite pointée VERS LE BAS (doigts selon -z monde), pour que les tuyaux
    de la poche restent en haut et en bas ;
  - mors se fermant d'AVANT en ARRIÈRE (axe x monde) : la poche, tenue par son bord
    plat, pend face au médecin placé devant le robot ;
  - bras levé sur la droite, aussi haut et aussi écarté du corps que possible ;
  - aucun contact (avec marge) avec plateau, sangles, tête, torse, bras gauche, objets.

Méthode : grille de positions du TCP (site right_tcp, centre de la pince), IK par
moindres carrés bornés (scipy) sur les 7 articulations du bras droit, plusieurs
graines ; on garde les poses atteintes et sans collision, puis le front de Pareto
(hauteur, écart au corps). Sorties : remise/poses_poche.json, images dans debug/.

    MUJOCO_GL=egl python3 ~/tars_med_ws/remise/pose_poche.py
"""
import json
import os
import pathlib

import mujoco
import numpy as np
from scipy.optimize import least_squares

W = pathlib.Path(os.path.expanduser("~/tars_med_ws"))
SCENE = W / "scene" / "scene_g1d_medicale.xml"
MARGE = 0.03            # distance mini bras droit / obstacles, en m
COTE = "right"

m = mujoco.MjModel.from_xml_path(str(SCENE))
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)
Q_REPOS = d.qpos.copy()

ART = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
       "wrist_roll", "wrist_pitch", "wrist_yaw"]
JNT = [m.joint(f"{COTE}_{a}_joint").id for a in ART]
QADR = np.array([m.jnt_qposadr[j] for j in JNT])
DADR = np.array([m.jnt_dofadr[j] for j in JNT])
BORNES = np.array([m.jnt_range[j] for j in JNT])
TCP = m.site(f"{COTE}_tcp").id
POIGNET = m.body(f"{COTE}_wrist_yaw_link").id
DOIGT = m.joint(f"{COTE}_dex1_finger_joint_1").id
DOIGTS_Q = [m.jnt_qposadr[m.joint(f"{COTE}_dex1_finger_joint_{k}").id] for k in (1, 2)]
TORSE = m.body("torso_link").id

# --- repère de la pince dans le poignet : doigts = x local, axe des mors ---------
R0 = d.xmat[POIGNET].reshape(3, 3)
AX_DOIGTS = np.array([1.0, 0, 0])                     # cf. PC-simu ik.AX_DOIGTS
AX_MORS = R0.T @ d.xaxis[DOIGT]                       # axe de glissement d'un mors
AX_MORS -= AX_DOIGTS * AX_MORS.dot(AX_DOIGTS)
AX_MORS /= np.linalg.norm(AX_MORS)
AX_3 = np.cross(AX_DOIGTS, AX_MORS)
L = np.column_stack([AX_DOIGTS, AX_MORS, AX_3])       # local
# cibles : doigts vers le bas, mors selon +x ou -x (symétrie de la pince)
CIBLES_R = []
for s in (1, -1):
    Wd = np.column_stack([[0, 0, -1.0], [s, 0, 0], np.cross([0, 0, -1.0], [s, 0, 0])])
    CIBLES_R.append(Wd @ L.T)                         # R_poignet voulu

# --- géoms pour la collision -----------------------------------------------------
def corps_de(g):
    return m.body(m.geom_bodyid[g]).name


BRAS_G = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g])
          and corps_de(g).startswith(COTE + "_")]
_ignore = ("world", "AGV", "Wheel", "Caster", "LZ_")
OBST_G = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g])
          and not corps_de(g).startswith(COTE + "_")
          and not any(k in corps_de(g) for k in _ignore)]
EPAULE = m.body(f"{COTE}_shoulder_pitch_link").id
_fromto = np.zeros(6)
# L'épaule est collée au torse et à l'attache de la sangle par construction (8 à 16 mm
# au repos) : shoulder_pitch/roll ne sont pas testés contre le torse ni la sangle (contact
# déjà exclu dans la scène) ; le reste de l'épaule demande seulement 5 mm. La marge
# MARGE s'applique à partir du coude.
PROXIMAL = {f"{COTE}_shoulder_pitch_link", f"{COTE}_shoulder_roll_link", f"{COTE}_shoulder_yaw_link"}
EXCLUS = {f"{COTE}_shoulder_pitch_link", f"{COTE}_shoulder_roll_link"}
PAIRES = []
for g1 in BRAS_G:
    for g2 in OBST_G:
        b1, b2 = corps_de(g1), corps_de(g2)
        if b1 in EXCLUS and (b2 == "torso_link" or b2.startswith("sangle")):
            continue
        PAIRES.append((g1, g2, 0.005 if b1 in PROXIMAL else MARGE))


def jeu_min(q):
    """Plus petit excédent de distance sur la marge demandée (m, >= 0 = OK),
    et la paire en cause."""
    d.qpos[:] = Q_REPOS
    d.qpos[QADR] = q
    for a in DOIGTS_Q:
        d.qpos[a] = 0.041                            # pince grande ouverte
    mujoco.mj_forward(m, d)
    best, paire = 1.0, None
    for g1, g2, marge in PAIRES:
        dist = mujoco.mj_geomDistance(m, d, g1, g2, marge + 0.02, _fromto) - marge
        if dist < best:
            best, paire = dist, (corps_de(g1), corps_de(g2))
    return best, paire


def residu(q, p, Rd):
    d.qpos[QADR] = q
    mujoco.mj_kinematics(m, d)
    R = d.xmat[POIGNET].reshape(3, 3)
    # écart sur la matrice entière : nul seulement si R = Rd (la partie
    # antisymétrique de R Rd^T s'annule aussi à 180°, pince retournée)
    return np.concatenate([d.site_xpos[TCP] - p, 0.15 * (R - Rd).ravel()])


def angle_deg(q, Rd):
    d.qpos[QADR] = q
    mujoco.mj_kinematics(m, d)
    E = d.xmat[POIGNET].reshape(3, 3) @ Rd.T
    return float(np.degrees(np.arccos(np.clip((np.trace(E) - 1) / 2, -1, 1))))


BUTEE_MIN = np.radians(15)   # marge mini à chaque butée articulaire (robot réel)


def butee(q):
    return float(np.min(np.minimum(q - BORNES[:, 0], BORNES[:, 1] - q)))


def ik(p, graines):
    """Solutions atteintes (err < 2 mm, 2°) sur les graines et les 2 cibles,
    triées de la plus proche du repos à la plus éloignée : [(q, err_pos, err_ang)]."""
    d.qpos[:] = Q_REPOS
    sols = []
    lo, hi = BORNES[:, 0] + BUTEE_MIN, BORNES[:, 1] - BUTEE_MIN   # butées + marge
    for Rd in CIBLES_R:
        for q0 in graines:
            r = least_squares(residu, np.clip(q0, lo, hi), bounds=(lo, hi), args=(p, Rd),
                              xtol=1e-10, ftol=1e-10, max_nfev=200)
            ep = np.linalg.norm(r.fun[:3])
            ea = angle_deg(r.x, Rd)
            if ep < 0.002 and ea < 2.0:
                sols.append((r.x.copy(), ep, ea))
    sols.sort(key=lambda s: np.linalg.norm(s[0] - Q_REPOS[QADR]))
    return sols


GRAINES = [
    np.array([0.0, -1.6, 0.0, 1.2, 0.0, 0.0, 0.0]),
    np.array([-0.8, -1.4, 0.8, 1.0, 0.0, -0.8, 0.0]),
    np.array([-1.5, -0.8, 1.2, 0.5, 1.0, 0.0, 0.5]),
    np.array([0.5, -2.0, -0.8, 1.5, -1.0, 0.5, 0.0]),
    np.array([-0.5, -2.2, 0.0, 0.3, 0.0, -1.2, 0.0]),
]


T0 = d.xpos[TORSE].copy()
EP0 = d.xpos[EPAULE].copy()


def ligne(z):
    """Toutes les positions de main à la hauteur z (un processus par hauteur)."""
    rng = np.random.default_rng(int(z * 1000))
    poses, voisins = [], {}
    for y in np.arange(-0.20, -0.86, -0.05):
        for x in (-0.05, 0.05, 0.15, 0.25):
            p = np.array([x, y, z])
            gr = GRAINES + [voisins[k] for k in voisins if np.linalg.norm(np.array(k) - p) < 0.08]
            gr += [rng.uniform(BORNES[:, 0], BORNES[:, 1]) for _ in range(2)]
            for q, e_p, e_a in ik(p, gr):            # la plus proche du repos d'abord
                jeu, paire = jeu_min(q)
                if jeu >= 0:
                    break
            else:
                continue
            voisins[tuple(p)] = q
            dist = float(np.hypot(p[0] - T0[0], p[1] - T0[1]))
            poses.append(dict(tcp=[round(float(v), 3) for v in p], q=[round(float(v), 4) for v in q],
                              hauteur_sol=round(float(p[2]), 3), ecart_torse=round(dist, 3),
                              au_dessus_epaule=round(float(p[2] - EP0[2]), 3),
                              jeu_mm=round(jeu * 1000, 1),
                              butee_deg=round(float(np.degrees(butee(q))), 1),
                              dist_repos_rad=round(float(np.linalg.norm(q - Q_REPOS[QADR])), 2)))
    return z, poses


def main():
    from multiprocessing import Pool
    print("torse", np.round(T0, 3), "épaule droite", np.round(EP0, 3))
    poses = []
    with Pool() as pool:
        for z, pz in pool.imap_unordered(ligne, np.arange(0.95, 1.66, 0.05)):
            poses += pz
            print("z = %.2f : %d poses valides" % (z, len(pz)), flush=True)

    # front de Pareto (hauteur, écart)
    front = [a for a in poses if not any(
        (b["hauteur_sol"] >= a["hauteur_sol"] and b["ecart_torse"] >= a["ecart_torse"]) and
        (b["hauteur_sol"] > a["hauteur_sol"] or b["ecart_torse"] > a["ecart_torse"]) for b in poses)]
    front.sort(key=lambda a: a["hauteur_sol"])
    print("front de Pareto :")
    for a in front:
        print("  tcp %s  hauteur %.2f m  écart %.2f m  marge en plus %.0f mm  butée %.0f°  dist. repos %.2f rad  q %s"
              % (a["tcp"], a["hauteur_sol"], a["ecart_torse"], a["jeu_mm"], a["butee_deg"], a["dist_repos_rad"],
                 np.round(np.degrees(a["q"]))))
    (W / "remise" / "poses_poche.json").write_text(json.dumps(dict(valides=poses, front=front), indent=1))
    return poses, front


if __name__ == "__main__":
    main()
