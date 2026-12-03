"""Robot G1-D MOBILE dans la scène d'animation + objets du plateau « collés à la pâte à modeler ».

Le vrai robot ne roule pas (base cassée au hackathon) : ici la base (AGV_link) est un corps
mocap déplacé par le script, sur un trajet écrit à l'avance. Les bras restent physiques
(actionneurs), le plateau est fixé au torse.

Pâte à modeler (comme sur le vrai plateau) :
  - un objet COLLÉ suit exactement le plateau : sa pose est recalée à chaque pas ;
  - l'effort qu'on exerce dessus est mesuré par sa dérive pendant un pas
    (F = masse x dérive / dt²) ;
  - il se DÉCOLLE tout seul quand une pince le saisit (les 2 doigts d'une même pince le
    touchent) ou quand on tire/pousse dessus plus de SEUIL_N pendant DUREE_S ;
  - il redevient alors un objet physique normal ; coller(nom) le recolle.
Le code de manipulation n'a donc rien à savoir : il ferme la pince, lève, l'objet vient.

    from robot_mobile import RobotMobile, Trajet
    rm = RobotMobile(m, d)
    rm.reinitialiser((-2.4, 0.3, 0.0))          # x, y, cap (rad)
    traj = Trajet([(-2.4, 0.3), (-0.8, 0.3), (1.0, -0.2)], cap_final=0.0)
    while d.time < traj.duree:
        rm.pas(traj(d.time))                    # au lieu de mujoco.mj_step
"""
import mujoco
import numpy as np

SEUIL_N = 8.0           # N, effort au-delà duquel l'objet est « arraché » de la pâte
DUREE_S = 0.02          # s, durée mini au-dessus du seuil
T_POSE = 0.4            # s, tassement des objets avant de les coller
VMAX = 0.45             # m/s, vitesse de la base
WMAX = 0.7              # rad/s, vitesse de rotation sur place


def quat_cap(cap):
    return np.array([np.cos(cap / 2), 0, 0, np.sin(cap / 2)])


def quat_mul(a, b):
    r = np.zeros(4)
    mujoco.mju_mulQuat(r, a, b)
    return r


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


class RobotMobile:
    def __init__(self, m, d, seuil=SEUIL_N, duree=DUREE_S):
        self.m, self.d = m, d
        self.base = m.body("AGV_link").id
        self.mocap = m.body_mocapid[self.base]
        assert self.mocap >= 0, "AGV_link n'est pas mocap : régénérer la scène"
        self.z_base = float(m.body_pos[self.base][2])
        self.seuil, self.n_seuil = seuil, max(1, int(round(duree / m.opt.timestep)))
        # objets du plateau = corps libres (freejoint) de la scène (le décor n'a aucun joint)
        self.corps, self.qadr, self.dadr = {}, {}, {}
        for b in range(m.nbody):
            if m.body_jntnum[b] and m.jnt_type[m.body_jntadr[b]] == mujoco.mjtJoint.mjJNT_FREE:
                o = m.body(b).name
                self.corps[o] = b
                self.qadr[o] = m.jnt_qposadr[m.body_jntadr[b]]
                self.dadr[o] = m.jnt_dofadr[m.body_jntadr[b]]
        self.masse = {o: float(m.body_subtreemass[b]) for o, b in self.corps.items()}
        self.effort = {}
        self.doigts = {c: (m.body(c + "_dex1_finger_link_1").id, m.body(c + "_dex1_finger_link_2").id)
                       for c in ("left", "right")}
        self.colles, self.rel, self.compteur = set(), {}, {}
        self.journal = []            # (temps, message)
        self.pose = (0.0, 0.0, 0.0)

    # ---- pose de la base -------------------------------------------------------------
    def placer(self, pose):
        x, y, cap = pose
        self.pose = (x, y, cap)
        self.d.mocap_pos[self.mocap] = (x, y, self.z_base)
        self.d.mocap_quat[self.mocap] = quat_cap(cap)
        self._recaler()

    def _repere(self):
        x, y, cap = self.pose
        return np.array([x, y, self.z_base]), quat_cap(cap)

    # ---- pâte à modeler -------------------------------------------------------------
    def coller(self, nom):
        """Colle l'objet là où il est, par rapport au plateau."""
        d = self.d
        p_b, q_b = self._repere()
        a = self.qadr[nom]
        p_o, q_o = d.qpos[a:a + 3].copy(), d.qpos[a + 3:a + 7].copy()
        self.rel[nom] = (self._R(q_b).T @ (p_o - p_b), quat_mul(quat_conj(q_b), q_o))
        self.colles.add(nom)
        self.compteur[nom] = 0

    def decoller(self, nom, raison="script"):
        if nom in self.colles:
            self.colles.discard(nom)
            self.journal.append((self.d.time, "%s décollé (%s)" % (nom, raison)))

    @staticmethod
    def _R(q):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, q)
        return R.reshape(3, 3)

    def _cible(self, o):
        p_b, q_b = self._repere()
        p_rel, q_rel = self.rel[o]
        return p_b + self._R(q_b) @ p_rel, quat_mul(q_b, q_rel)

    def _recaler(self):
        """Objets collés : pose exacte par rapport à la base (aucune glissade en roulant)."""
        for o in self.colles:
            p, q = self._cible(o)
            a, v = self.qadr[o], self.dadr[o]
            self.d.qpos[a:a + 3] = p
            self.d.qpos[a + 3:a + 7] = q
            self.d.qvel[v:v + 6] = 0.0

    def _saisis(self):
        """Objets touchés par les 2 doigts d'une même pince."""
        m, d = self.m, self.d
        touche = {}
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            for a, b in ((b1, b2), (b2, b1)):
                touche.setdefault(a, set()).add(b)
        out = set()
        for o in self.colles:
            t = touche.get(self.corps[o], set())
            if any(f1 in t and f2 in t for f1, f2 in self.doigts.values()):
                out.add(o)
        return out

    def _verifier(self):
        d = self.d
        for o in self._saisis():
            self.decoller(o, "saisi par la pince")
        dt2 = self.m.opt.timestep ** 2
        for o in list(self.colles):
            a = self.qadr[o]
            # effort net exercé pendant le pas (hors poids : l'objet repose dans sa case)
            f = self.masse[o] * float(np.linalg.norm(d.qpos[a:a + 3] - self._cible(o)[0])) / dt2
            self.effort[o] = f
            self.compteur[o] = self.compteur[o] + 1 if f > self.seuil else 0
            if self.compteur[o] >= self.n_seuil:
                self.decoller(o, "arraché, %.1f N" % f)

    # ---- boucle ----------------------------------------------------------------------
    def reinitialiser(self, pose=(0.0, 0.0, 0.0), cle=0):
        """Keyframe, tassement des objets dans leurs cases (robot à l'origine), collage,
        puis robot placé à `pose` avec ses objets."""
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, cle)
        self.colles.clear()
        self.journal.clear()
        self.pose = (0.0, 0.0, 0.0)
        self.placer(self.pose)
        while d.time < T_POSE:
            mujoco.mj_step(m, d)
        for o in self.corps:
            self.coller(o)
        self.placer(pose)
        mujoco.mj_forward(m, d)
        d.time = 0.0

    def pas(self, pose=None):
        if pose is not None:
            self.placer(pose)
        else:
            self._recaler()
        mujoco.mj_step(self.m, self.d)
        self._verifier()

    def ecarts_objets(self):
        """Écart (m) entre chaque objet collé et sa place sur le plateau."""
        return {o: float(np.linalg.norm(self.d.qpos[self.qadr[o]:self.qadr[o] + 3] - self._cible(o)[0]))
                for o in self.colles}


class Trajet:
    """Trajet de base différentielle : pour chaque tronçon, rotation sur place vers le
    point suivant puis ligne droite ; enfin rotation vers cap_final. Profils en
    minimum-jerk (départs/arrêts doux). Appel : traj(t) -> (x, y, cap)."""

    def __init__(self, points, cap_initial=None, cap_final=None, vmax=VMAX, wmax=WMAX, pause=0.3):
        pts = [np.array(p, float) for p in points]
        cap = cap_initial if cap_initial is not None else np.arctan2(*(pts[1] - pts[0])[::-1])
        self.mvts = []                       # (t0, T, (x0, y0, c0), (x1, y1, c1))
        t = 0.0

        def ajouter(a, b):
            nonlocal t
            dist, dcap = np.hypot(b[0] - a[0], b[1] - a[1]), abs(b[2] - a[2])
            if dist < 1e-6 and dcap < 1e-6:
                return
            T = max(1.9 * dist / vmax, 1.9 * dcap / wmax, 0.8)
            self.mvts.append((t, T, a, b))
            t += T + pause

        etat = (pts[0][0], pts[0][1], cap)
        for p in pts[1:]:
            c = np.arctan2(p[1] - etat[1], p[0] - etat[0])
            c = etat[2] + (c - etat[2] + np.pi) % (2 * np.pi) - np.pi      # plus court
            ajouter(etat, (etat[0], etat[1], c))
            etat = (etat[0], etat[1], c)
            ajouter(etat, (p[0], p[1], c))
            etat = (p[0], p[1], c)
        if cap_final is not None:
            c = etat[2] + (cap_final - etat[2] + np.pi) % (2 * np.pi) - np.pi
            ajouter(etat, (etat[0], etat[1], c))
            etat = (etat[0], etat[1], c)
        self.depart = (pts[0][0], pts[0][1], cap)
        self.fin = etat
        self.duree = t

    def __call__(self, t):
        pose = self.depart
        for t0, T, a, b in self.mvts:
            if t < t0:
                return pose
            s = min(1.0, (t - t0) / T)
            s = s ** 3 * (10 - 15 * s + 6 * s * s)
            pose = tuple(a[i] + (b[i] - a[i]) * s for i in range(3))
        return pose
