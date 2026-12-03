"""Planificateur de trajectoire SANS COLLISION du bras droit, de n'importe quelle
position de départ jusqu'à la pose finale « tenir la poche » (pose B, choisie par
l'utilisateur le 2026-12-03).

Méthode (classique, robuste, sans dépendance) :
  1. sortie de zone : si le départ est trop près d'un obstacle (ex. pince dans une
     case), petits pas aléatoires qui n'approchent jamais plus les obstacles,
     jusqu'à retrouver la marge ;
  2. chemin direct essayé d'abord ; sinon RRT-Connect dans l'espace articulaire
     (7 articulations du bras droit) ;
  3. raccourcissement du chemin (shortcut) puis découpage en segments.
Collision = distances réelles MuJoCo (mj_geomDistance) entre le bras droit (pince
ouverte) et tout le reste de la scène : table, plateau, objets, torse, tête, base,
bras gauche. Marge : MARGE_TRAJ à partir du coude, 3 mm pour l'épaule.

    from planif import Planif
    pl = Planif()                       # charge la scène principale
    chemin = pl.planifier(q_depart)     # liste de q (7,) ou None
"""
import json
import os
import pathlib
import time

import mujoco
import numpy as np

W = pathlib.Path(os.path.expanduser("~/tars_med_ws"))
SCENE = W / "scene" / "scene_g1d_medicale.xml"
POSE_FINALE = W / "remise" / "pose_finale.json"
MARGE_TRAJ = 0.015          # m, à partir du coude
MARGE_EPAULE = 0.003        # m, épaule (collée au torse par construction)
PAS_VERIF = 0.04            # rad, finesse de vérification des segments
PAS_RRT = 0.25              # rad, extension maxi de l'arbre
ART = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
       "wrist_roll", "wrist_pitch", "wrist_yaw"]


class Planif:
    def __init__(self, scene=SCENE, cote="right", graine=0):
        self.m = m = mujoco.MjModel.from_xml_path(str(scene))
        self.d = d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        self.q_repos_scene = d.qpos.copy()
        self.cote = cote
        jnt = [m.joint(f"{cote}_{a}_joint").id for a in ART]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jnt])
        self.bornes = np.array([m.jnt_range[j] for j in jnt])
        self.lo, self.hi = self.bornes[:, 0] + 1e-3, self.bornes[:, 1] - 1e-3
        self.doigts = [m.jnt_qposadr[m.joint(f"{cote}_dex1_finger_joint_{k}").id] for k in (1, 2)]
        self.rng = np.random.default_rng(graine)
        self.q_finale = np.array(json.loads(POSE_FINALE.read_text())["q"])

        nom = lambda g: m.body(m.geom_bodyid[g]).name
        actif = lambda g: m.geom_contype[g] or m.geom_conaffinity[g]
        bras = [g for g in range(m.ngeom) if actif(g) and nom(g).startswith(cote + "_")]
        ignore = ("world",)
        obst = [g for g in range(m.ngeom) if actif(g) and not nom(g).startswith(cote + "_")
                and nom(g) not in ignore]
        epaule = {f"{cote}_shoulder_{a}_link" for a in ("pitch", "roll", "yaw")}
        exclus = {f"{cote}_shoulder_pitch_link", f"{cote}_shoulder_roll_link"}
        self.paires = []
        for g1 in bras:
            for g2 in obst:
                if nom(g1) in exclus and nom(g2) == "torso_link":
                    continue
                self.paires.append((g1, g2, MARGE_EPAULE if nom(g1) in epaule else MARGE_TRAJ))
        self.nom = nom
        self._ft = np.zeros(6)
        self.n_verif = 0

    # ---- collision --------------------------------------------------------------
    def poser(self, q, q_scene=None):
        d = self.d
        d.qpos[:] = self.q_repos_scene if q_scene is None else q_scene
        d.qpos[self.qadr] = q
        for a in self.doigts:
            d.qpos[a] = 0.041                       # pince grande ouverte (pire cas)
        mujoco.mj_forward(self.m, d)

    def jeu(self, q, detail=False):
        """Plus petit excédent de distance sur la marge (m) ; >= 0 = pose valide."""
        self.n_verif += 1
        self.poser(q)
        best, paire = 1.0, None
        for g1, g2, marge in self.paires:
            dist = mujoco.mj_geomDistance(self.m, self.d, g1, g2, marge + 0.01, self._ft) - marge
            if dist < best:
                best, paire = dist, (g1, g2)
                if best < -0.05 and not detail:
                    break
        if detail:
            return best, (self.nom(paire[0]), self.nom(paire[1])) if paire else None
        return best

    def valide(self, q):
        return self.jeu(q) >= 0

    def segment_libre(self, a, b, seuil=0.0):
        n = int(np.ceil(np.max(np.abs(b - a)) / PAS_VERIF))
        for k in range(1, n + 1):
            if self.jeu(a + (b - a) * k / n) < seuil:
                return False
        return True

    # ---- 1. sortie de zone -----------------------------------------------------
    def degager(self, q, essais=400):
        """Depuis une pose trop proche d'un obstacle : petits pas qui ne réduisent
        jamais le jeu, jusqu'à jeu >= 0. Renvoie la liste des poses (départ inclus)."""
        chemin, j = [q.copy()], self.jeu(q)
        if j < -MARGE_TRAJ - 0.002:
            raise ValueError("départ en collision (pénétration %.1f mm)" % (-(j + MARGE_TRAJ) * 1000))
        for _ in range(essais):
            if j >= 0:
                return chemin
            pas = self.rng.normal(0, 0.06, 7)
            q2 = np.clip(chemin[-1] + pas, self.lo, self.hi)
            j2 = self.jeu(q2)
            if j2 > j + 1e-4:
                chemin.append(q2)
                j = j2
        return None

    # ---- 2. RRT-Connect -------------------------------------------------------
    def _etendre(self, arbre, parents, q_cible):
        i = int(np.argmin(np.linalg.norm(np.array(arbre) - q_cible, axis=1)))
        q_proche = arbre[i]
        v = q_cible - q_proche
        n = np.linalg.norm(v)
        q_new = q_cible if n <= PAS_RRT else q_proche + v / n * PAS_RRT
        if self.segment_libre(q_proche, q_new):
            arbre.append(q_new)
            parents.append(i)
            return len(arbre) - 1, np.allclose(q_new, q_cible)
        return None, False

    def _connecter(self, arbre, parents, q_cible):
        while True:
            k, atteint = self._etendre(arbre, parents, q_cible)
            if k is None:
                return None
            if atteint:
                return k

    @staticmethod
    def _remonter(arbre, parents, k):
        out = []
        while k >= 0:
            out.append(arbre[k])
            k = parents[k]
        return out[::-1]

    def rrt_connect(self, qa, qb, iters=3000, biais=0.1):
        depart = qa.copy()                         # qa/qb s'échangent à chaque tour
        A, pA = [qa], [-1]
        B, pB = [qb], [-1]
        for it in range(iters):
            q_alea = qb if self.rng.random() < biais else self.rng.uniform(self.lo, self.hi)
            k, _ = self._etendre(A, pA, q_alea)
            if k is not None:
                k2 = self._connecter(B, pB, A[k])
                if k2 is not None:
                    ca, cb = self._remonter(A, pA, k), self._remonter(B, pB, k2)
                    chemin = ca + cb[::-1][1:]
                    return chemin if np.allclose(chemin[0], depart) else chemin[::-1]
            A, pA, B, pB = B, pB, A, pA
            qa, qb = qb, qa
        return None

    # ---- 3. raccourcis ----------------------------------------------------------
    def raccourcir(self, chemin, essais=150):
        chemin = list(chemin)
        for _ in range(essais):
            if len(chemin) <= 2:
                break
            i, j = sorted(self.rng.choice(len(chemin), 2, replace=False))
            if j - i < 2:
                continue
            if self.segment_libre(chemin[i], chemin[j]):
                chemin = chemin[:i + 1] + chemin[j:]
        return chemin

    # ---- tout --------------------------------------------------------------------
    def planifier(self, q_depart, q_but=None, verbeux=False):
        t0, self.n_verif = time.time(), 0
        q_but = self.q_finale if q_but is None else q_but
        q_depart = np.clip(np.asarray(q_depart, float), self.lo, self.hi)
        debut = self.degager(q_depart)
        if debut is None:
            if verbeux:
                print("  impossible de dégager le départ")
            return None
        qa = debut[-1]
        if self.segment_libre(qa, q_but):
            milieu, mode = [qa, q_but], "direct"
        else:
            milieu, mode = self.rrt_connect(qa, q_but), "rrt"
            if milieu is None:
                if verbeux:
                    print("  RRT : échec")
                return None
            milieu = self.raccourcir(milieu)
        chemin = debut[:-1] + milieu
        assert np.allclose(chemin[0], q_depart) and np.allclose(chemin[-1], q_but), "chemin dans le mauvais sens"
        self.info = dict(mode=mode, points=len(chemin), degagement=len(debut) - 1,
                         duree_s=time.time() - t0, verifs=self.n_verif)
        if verbeux:
            print("  %(mode)s, %(points)d points, dégagement %(degagement)d pas, "
                  "%(duree_s).2f s, %(verifs)d vérifications" % self.info)
        return chemin


def depart_aleatoire(pl, rng, valide=True):
    """Pose de départ au hasard dans les butées (valide = avec la marge)."""
    while True:
        q = rng.uniform(pl.lo, pl.hi)
        j = pl.jeu(q)
        if (j >= 0) if valide else (j >= -MARGE_TRAJ):
            return q
