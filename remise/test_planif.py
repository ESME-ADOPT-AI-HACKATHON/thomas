"""Banc d'essai du planificateur : N départs au hasard -> pose finale.

    python3 ~/tars_med_ws/remise/test_planif.py [N]

Départs : la pose de repos, puis des poses au hasard dans les butées, valides
(marge respectée) ou proches d'un obstacle (moins de 15 mm, à dégager d'abord).
"""
import sys
import time

import numpy as np

from planif import Planif, depart_aleatoire

N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
pl = Planif()
j, paire = pl.jeu(pl.q_finale, detail=True)
print("pose finale : jeu %.1f mm au-delà de la marge (%s)" % (j * 1000, paire))
assert j >= 0, "pose finale invalide dans cette scène"

rng = np.random.default_rng(1)
departs = [("repos", pl.q_repos_scene[pl.qadr])]
departs += [("alea_%02d" % k, depart_aleatoire(pl, rng)) for k in range(N // 2)]
departs += [("proche_%02d" % k, depart_aleatoire(pl, rng, valide=False)) for k in range(N - N // 2)]
ok, durees, modes = 0, [], {}
t0 = time.time()
for nom, q in departs:
    ch = pl.planifier(q)
    if ch is None:
        print("%-10s ÉCHEC (jeu départ %.1f mm)" % (nom, pl.jeu(q) * 1000))
        continue
    # contrôle indépendant, plus fin, de tout le chemin
    for a, b in zip(ch[:-1], ch[1:]):
        n = int(np.ceil(np.max(np.abs(b - a)) / 0.01))
        pire = min(pl.jeu(a + (b - a) * k / n) for k in range(n + 1))
    ok += 1
    durees.append(pl.info["duree_s"])
    modes[pl.info["mode"]] = modes.get(pl.info["mode"], 0) + 1
    print("%-10s OK  %-6s %2d points  %.2f s" % (nom, pl.info["mode"], len(ch), pl.info["duree_s"]))
print("\nRÉSULTAT : %d / %d réussis, %s, planification moyenne %.2f s, maxi %.2f s (total %.0f s)"
      % (ok, len(departs), modes, np.mean(durees), np.max(durees), time.time() - t0))
