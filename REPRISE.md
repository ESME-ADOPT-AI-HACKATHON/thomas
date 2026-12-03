# Reprise du projet sur un autre PC (PC de simu, Ubuntu natif)

Écrit le 2026-12-03 pour continuer le travail sur le PC de simulation (gros CPU + GPU,
Ubuntu natif, piloté par RustDesk, Claude Code installé dessus). Le contexte complet et
les règles sont dans `CLAUDE.md` (Claude Code le lit automatiquement) ; ce fichier dit
comment installer, et où on en est.

## 1. Installation

Le dossier DOIT être `~/tars_med_ws` (plusieurs scripts utilisent ce chemin).

```bash
git clone https://github.com/ESME-ADOPT-AI-HACKATHON/thomas.git ~/tars_med_ws
cd ~/tars_med_ws

# Python : versions figées (MuJoCo 3.2.6, numpy < 2)
pip3 install --user "mujoco==3.2.6" "numpy<2.0" scipy pillow opencv-python
#   Ubuntu 24.04 : pip refuse d'installer hors venv -> soit ajouter
#   --break-system-packages, soit :
#   python3 -m venv ~/venv_tars && source ~/venv_tars/bin/activate && pip install ...

# vérification
python3 -c "import mujoco, numpy; print(mujoco.__version__, numpy.__version__)"   # 3.2.6 1.x
```

Optionnel (seulement pour régénérer le modèle du robot depuis l'URDF, ou consulter les
dépôts de l'équipe ; `src/` n'est pas versionné) :

```bash
mkdir -p ~/tars_med_ws/src && cd ~/tars_med_ws/src
git clone https://github.com/ESME-ADOPT-AI-HACKATHON/PC-simu.git          # JAMAIS de push dedans
git clone --depth 1 https://github.com/unitreerobotics/unitree_ros.git && touch unitree_ros/COLCON_IGNORE
```

ROS 2 Humble n'est pas nécessaire pour la simulation/animation.

## 2. Vérifier que tout marche

```bash
cd ~/tars_med_ws
python3 animation_mujoco/build_scene_animation.py        # recrée textures/ (~30 s) + la scène
python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/animation_mujoco/scene_animation.xml
python3 animation_mujoco/demo_deplacement.py             # robot qui sort de la tente (viewer)
MUJOCO_GL=egl python3 animation_mujoco/captures.py       # images dans debug/animation_*.png
MUJOCO_GL=egl python3 animation_mujoco/demo_deplacement.py --sans-ecran --test-arrachement
python3 remise/remise_poche.py                           # action « tenir la poche » (viewer)
```

Sur ce PC, `MUJOCO_GL=egl` utilise la carte graphique (pilote NVIDIA) : les vidéos
sans écran doivent être bien plus rapides que sous WSL. Si EGL pose problème, lancer
avec un écran (session RustDesk) et sans `MUJOCO_GL`.

## 3. Où on en est (2026-12-03)

Fait :
- Objets médicaux du plateau (objets/), scène principale G1-D (scene/).
- Action « tenir la poche de perfusion » (remise/) : pose B2, planificateur RRT-Connect,
  15/15 en physique. En attente : dimensions de la poche (l'utilisateur les donnera).
- ANIMATION POUR LE PITCH (animation_mujoco/) :
  - étape 1 : décor fixe sans physique (tente, caisses, barils, brancard, fusils) ;
  - étape 2 : robot mobile (base en mocap, trajet scripté tente -> mur), objets du
    plateau « collés à la pâte à modeler » (se décollent si une pince les saisit ou
    tire > 8 N) ;
  - décor refait : mur de GABIONS type HESCO (5 + 2 retours, abri en U), sol d'herbe
    olive + zone de terre battue avec cailloux (textures générées par textures.py).

À faire, dans l'ordre prévu :
1. Arbres / forêt, herbe 3D, rochers : Kenney Nature Kit (CC0, kenney.nl). Claude doit
   d'abord donner le nom et la taille de l'archive et attendre l'accord de
   l'utilisateur avant de télécharger ; modèles convertis dans animation_mujoco/assets/.
2. Soldats : corps en morceaux rigides mocap, animés par poses clés (A touché à
   l'épaule qui tombe ; B se met à couvert, secourt A, appelle le robot).
3. Fin du scénario : arrêt du robot près de B, remise de la seringue (provisoire en
   attendant le code de manipulation des camarades), échange objet physique -> copie
   visuelle dans la main de B, injection.
4. Caméra(s) qui suivent l'action ; plus tard, modèles low-poly importés, Blender si
   vraiment nécessaire.

## 4. Règles importantes (rappel, détail dans CLAUDE.md)

- Commit / push UNIQUEMENT quand l'utilisateur le demande. Dépôt = thomas, branche main.
- Ne jamais modifier ni pousser dans PC-simu ; ne jamais modifier src/unitree_mujoco.
- Les fichiers *.xml de scene/ et animation_mujoco/ sont GÉNÉRÉS : modifier les scripts
  et les relancer.
- Avancer par petites étapes, vérifier avec des images dans debug/.

## 5. Message pour démarrer Claude Code sur le PC de simu

Lancer `claude` dans `~/tars_med_ws`, puis :

> On reprend le projet T.A.R.S.-Med sur le PC de simulation (Ubuntu natif, gros GPU).
> Lis CLAUDE.md et REPRISE.md, vérifie l'installation (section 2 de REPRISE.md) et
> dis-moi si tout fonctionne. Ensuite on continue l'animation : étape suivante = les
> arbres avec le Kenney Nature Kit (donne-moi le nom et la taille avant de télécharger).
