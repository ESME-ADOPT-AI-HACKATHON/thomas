"""Textures GÉNÉRÉES (procédurales, aucune licence) pour la scène d'animation.

  textures/gabion.png      toile beige plissée + grillage soudé (1 m x 1 m, raccordable)
  textures/gabion_terre.png  terre de remplissage (dessus des gabions)
  textures/sol.png         tout le terrain (TERRAIN x TERRAIN m) : herbe partout, zone de
                           terre battue autour du robot, des soldats et du chemin depuis la
                           tente, petits cailloux peints

    python3 ~/tars_med_ws/animation_mujoco/textures.py          (appelé aussi par le build)
"""
import pathlib

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from scipy import ndimage

ICI = pathlib.Path(__file__).resolve().parent
DOSSIER = ICI / "textures"
TERRAIN = 40.0           # m, côté du sol texturé (centré sur l'origine)
PX_SOL = 4096            # px -> ~1 cm / px
# zone dégagée (terre) = union d'ellipses (x, y, rayon x, rayon y), en mètres monde
CLAIRIERE = [(0.7, 0.0, 2.9, 2.6),        # robot + soldats derrière le mur
             (-1.8, 0.3, 1.8, 1.3),       # chemin depuis la tente
             (-3.3, 0.3, 1.9, 2.5),       # sol de la tente
             (2.6, 0.0, 1.6, 3.0)]        # pied du mur
GRAINE = 11
VERT = np.array([0.27, 0.36, 0.14])      # herbe verte (olive)
SEC = np.array([0.48, 0.46, 0.26])       # herbe sèche


def bruit(n, echelle, rng, tuile=False):
    """Bruit lisse [0, 1] de taille n x n, motif de ~echelle px."""
    k = max(2, int(round(n / echelle)))
    b = rng.random((k, k))
    if tuile:
        b = np.pad(b, ((0, 1), (0, 1)), mode="wrap")
        z = ndimage.zoom(b, (n + n / k) / (k + 1), order=3)[:n, :n]
    else:
        z = ndimage.zoom(b, n / k, order=3)[:n, :n]
    z = (z - z.min()) / (np.ptp(z) + 1e-9)
    return z


def fractal(n, echelles, rng, tuile=False):
    z = sum(bruit(n, e, rng, tuile) * w for e, w in echelles)
    return (z - z.min()) / (np.ptp(z) + 1e-9)


# ---- gabion -----------------------------------------------------------------------------
def gabion(n=1024, mailles=13):
    rng = np.random.default_rng(GRAINE)
    u, v = np.meshgrid(np.arange(n) / n, np.arange(n) / n)
    # toile : plis horizontaux affaissés (fréquences entières -> raccordable), grain
    # plis : vagues horizontales irrégulières (la toile s'affaisse entre les fils),
    # ombre marquée sous chaque pli (profil asymétrique)
    onde = 5 * v + 0.18 * np.sin(2 * np.pi * 2 * u) + 0.07 * np.sin(2 * np.pi * 5 * u + 1.0) \
        + 0.05 * np.sin(2 * np.pi * (3 * u + 2 * v))
    ph = (onde % 1.0)
    plis = np.where(ph < 0.75, ph / 0.75, (1 - ph) / 0.25) ** 1.5
    plis2 = 0.5 + 0.5 * np.sin(2 * np.pi * (11 * v + 0.4 * np.sin(2 * np.pi * 3 * u)))
    grain = fractal(n, [(64, 0.5), (16, 0.3), (4, 0.2)], rng, tuile=True)
    lum = 0.70 + 0.28 * plis + 0.05 * plis2 + 0.08 * (grain - 0.5)
    base = np.array([0.78, 0.69, 0.52])
    img = np.clip(lum[..., None] * base, 0, 1)
    # salissures en bas de chaque mètre (terre remontée)
    img *= (1 - 0.10 * np.clip(1 - v * 4, 0, 1) * grain)[..., None]
    im = Image.fromarray((img * 255).astype(np.uint8))
    # grillage : ombre portée sur la toile puis fil galvanisé
    ombre = Image.new("L", (n, n), 0)
    fil = Image.new("L", (n, n), 0)
    do, dfil = ImageDraw.Draw(ombre), ImageDraw.Draw(fil)
    for k in range(mailles):
        p = int(round(k * n / mailles))
        for dr, dec, w in ((do, 7, 4), (dfil, 0, 3)):
            for q in (p + dec - n, p + dec):          # raccord aux bords
                dr.line([(q, 0), (q, n)], fill=255, width=w)
                dr.line([(0, q), (n, q)], fill=255, width=w)
    ombre = ombre.filter(ImageFilter.GaussianBlur(3))
    a = np.asarray(im).astype(float) / 255
    a *= (1 - 0.22 * np.asarray(ombre)[..., None] / 255)
    f = np.asarray(fil.filter(ImageFilter.GaussianBlur(0.7))).astype(float)[..., None] / 255
    metal = 0.48 + 0.20 * (np.sin(2 * np.pi * (u + v) * 40)[..., None] * 0.5 + 0.5)
    a = a * (1 - f) + f * metal * np.array([0.92, 0.93, 0.95])
    return Image.fromarray((np.clip(a, 0, 1) * 255).astype(np.uint8))


def gabion_terre(n=512):
    rng = np.random.default_rng(GRAINE + 1)
    z = fractal(n, [(80, 0.4), (20, 0.35), (5, 0.25)], rng, tuile=True)
    img = (0.75 + 0.35 * (z - 0.5))[..., None] * np.array([0.47, 0.38, 0.27])
    return Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))


# ---- sol --------------------------------------------------------------------------------
def monde_vers_px(x, y, n=PX_SOL):
    """Repère monde -> pixel de sol.png (colonne = x, ligne 0 = +y : à vérifier au rendu)."""
    return (x / TERRAIN + 0.5) * n, (0.5 - y / TERRAIN) * n


def sol(n=PX_SOL):
    rng = np.random.default_rng(GRAINE + 2)
    m_par_px = TERRAIN / n
    xs = (np.arange(n) + 0.5) * m_par_px - TERRAIN / 2
    X, Y = np.meshgrid(xs, -xs)                       # ligne 0 = +y
    # masque de terre : ellipses + bord irrégulier
    d = np.full((n, n), 9.0)
    for cx, cy, rx, ry in CLAIRIERE:
        d = np.minimum(d, np.sqrt(((X - cx) / rx) ** 2 + ((Y - cy) / ry) ** 2))
    bord = fractal(n, [(400, 0.5), (120, 0.3), (30, 0.2)], rng)
    terre = np.clip((1.0 + 0.35 * (bord - 0.5) - d) / 0.12, 0, 1)
    # touffes d'herbe clairsemées dans la terre, plaques de terre dans l'herbe
    plaques = fractal(n, [(300, 0.6), (60, 0.4)], rng)
    terre = np.clip(terre - 0.55 * np.clip((plaques - 0.72) / 0.1, 0, 1) * terre
                    + 0.8 * np.clip((plaques - 0.86) / 0.05, 0, 1) * (1 - terre), 0, 1)

    # herbe : vert olive varié (grandes zones sèches/vertes) + brins
    zones = fractal(n, [(900, 0.5), (250, 0.3), (60, 0.2)], rng)
    vert, sec = VERT, SEC
    herbe = vert * (1 - zones[..., None] * 0.55) + sec * (zones[..., None] * 0.55)
    herbe *= (0.80 + 0.35 * fractal(n, [(12, 0.5), (4, 0.5)], rng))[..., None]
    # terre : brun clair, ornières légères, grain
    grain = fractal(n, [(150, 0.35), (25, 0.35), (6, 0.3)], rng)
    terre_c = (0.82 + 0.30 * (grain - 0.5))[..., None] * np.array([0.56, 0.46, 0.33])
    img = herbe * (1 - terre[..., None]) + terre_c * terre[..., None]
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))

    # brins d'herbe (traits courts) là où il y a de l'herbe
    dr = ImageDraw.Draw(im)
    nb = int(n * n * 0.035)
    px, py = rng.integers(0, n, nb), rng.integers(0, n, nb)
    garde = terre[py, px] < 0.5
    for x, y, ang, lg, c in zip(px[garde], py[garde], rng.uniform(0, 2 * np.pi, nb)[garde],
                                rng.uniform(3, 9, nb)[garde], rng.uniform(0.55, 1.35, nb)[garde]):
        col = tuple(int(255 * min(1, k * c)) for k in (0.33, 0.46, 0.18))
        dr.line([(x, y), (x + lg * np.cos(ang), y + lg * np.sin(ang))], fill=col, width=1)
    # petits cailloux (plus nombreux sur la terre)
    for _ in range(int(n * n * 0.0009)):
        x, y = int(rng.integers(0, n)), int(rng.integers(0, n))
        if terre[y, x] < 0.5 and rng.random() < 0.95:
            continue
        r = rng.uniform(1.5, 5) * (1.5 if rng.random() < 0.08 else 1)
        g = rng.uniform(0.38, 0.60)
        col = (int(255 * g), int(255 * g * 0.97), int(255 * g * 0.92))
        dr.ellipse([x - r + 1, y - r * 0.7 + 1, x + r + 1, y + r * 0.7 + 1], fill=(60, 50, 38))  # ombre
        dr.ellipse([x - r, y - r * 0.7, x + r, y + r * 0.7], fill=col)
        dr.ellipse([x - r * 0.5, y - r * 0.55, x + r * 0.2, y - r * 0.1], fill=tuple(min(255, int(c * 1.15)) for c in col))
    return im


def herbe(n=1024):
    """Herbe raccordable (4 m x 4 m) pour le sol lointain, au-delà du terrain texturé."""
    rng = np.random.default_rng(GRAINE + 3)
    zones = fractal(n, [(400, 0.5), (100, 0.3), (25, 0.2)], rng, tuile=True)
    img = VERT * (1 - zones[..., None] * 0.55) + SEC * (zones[..., None] * 0.55)
    img *= (0.80 + 0.35 * fractal(n, [(12, 0.5), (4, 0.5)], rng, tuile=True))[..., None]
    return Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))


def generer(forcer=False):
    DOSSIER.mkdir(exist_ok=True)
    for nom, f in (("gabion.png", gabion), ("gabion_terre.png", gabion_terre), ("sol.png", sol),
                   ("herbe.png", herbe)):
        p = DOSSIER / nom
        if forcer or not p.exists():
            f().save(p)
            print("texture écrite :", p)


if __name__ == "__main__":
    generer(forcer=True)
