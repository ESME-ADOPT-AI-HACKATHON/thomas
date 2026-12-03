# T.A.R.S.-Med — manipulation (Thomas)

Workspace de la partie manipulation du robot médical T.A.R.S.-Med
(hackathon ESME Adopt AI). Contexte, choix techniques et règles : voir `CLAUDE.md`.
Reprendre le travail sur un autre PC (installation, état d'avancement) : voir `REPRISE.md`.

## Contenu

| Dossier | Rôle |
| --- | --- |
| `models/` | `g1_dex1.xml` : Unitree G1-D + 2 pinces Dex1-1 en MJCF, torse fixe. Généré par `build_g1_dex1.py` depuis l'URDF officiel `unitree_ros`. `meshes/` : maillages Unitree. |
| `scene/` | **Scène principale `scene_g1d_medicale.xml`** : G1-D sur base mobile + plateau + ceinture + sangles + objets, générée par `build_scene_g1d.py`. Fichiers de base (plateau, ceinture, cases, ancien G1 à jambes) COPIÉS de PC-simu (voir `SOURCE_PC-SIMU.txt`) pour ne jamais modifier ce dépôt. `sangles.py` : triangles des sangles ; `demo_sangles.py` : démo en temps réel. `scene_medicale.xml` = ancienne scène avec le G1 à jambes de PC-simu (compatibilité, nécessite `installer_assets.sh`). |
| `objets/` | Objets médicaux du plateau en primitives MuJoCo (`objets_medicaux.py`, écrit dans `scene/`) et vérification sans robot (`voir_objets.py`). |
| `remise/` | Action « tenir la poche de perfusion » : bras droit levé sur le côté, pince vers le bas. `pose_poche.py` cherche les poses, `pose_finale.json` = pose B2 retenue, `planif.py` = planificateur sans collision (RRT-Connect) depuis n'importe quelle position, `remise_poche.py` = séquence en physique (montée pince ouverte, attente, fermeture douce, maintien). |
| `animation_mujoco/` | Scène d'animation pour le pitch : poste de combat (mur de gabions type HESCO, fusils, caisses, tente, brancard, sol d'herbe avec zone de terre dégagée), robot avec le plateau porté au torse. `build_scene_animation.py` génère `scene_animation.xml` ; décor 100 % visuel (aucun joint, aucune collision). `textures.py` génère les textures (toile grillagée, sol, herbe) dans `textures/` (non versionné, recréé par le build). `captures.py` = images de contrôle depuis chaque caméra. `robot_mobile.py` : base du robot déplacée sur un trajet scripté (mocap) + objets du plateau « collés à la pâte à modeler » (suivent le plateau, se décollent quand une pince les saisit ou tire > 8 N). `demo_deplacement.py` : le robot sort de la tente et roule jusqu'au mur. |
| `debug/` | Images de contrôle. |

Objets modélisés : seringue (case 1), compresse (case 6, au centre), boîte 3M Micropore
(case 5, à la place du pansement thoracique), rouleau de sparadrap (case 8),
ciseaux (case 9), boîte de Doliprane (case 7), pack de 8 unidoses de sérum
physiologique en 4 x 2, couché à plat (case 4). Les cases 2 et 3 sont vides pour l'instant (les cylindres
orange de test de PC-simu sont retirés ; `GARDER_CYLINDRES_TEST = True` dans
`objets_medicaux.py` pour les remettre).

Plateau : depuis le 2026-12-03 il est **posé sur une table** devant le robot (les
sangles ont été refusées par l'organisation), à la même place qu'avant par rapport au
torse. L'ancienne version portée est gardée dans `scene/scene_g1d_sangles.xml`.

Ancienne version, sangles : le plateau est porté par deux sangles (haut de l'épaule -> coin avant
extérieur du plateau). De chaque côté, une plaque triangulaire fixe (épaule, coin
avant, coin arrière extérieur) empêche le bras de passer SOUS la sangle ; le bras
reste libre au-dessus et sur le côté. Ce sont des obstacles physiques seulement :
les trajectoires/IK de l'équipe ne les connaissent pas.

## Mise en place (Ubuntu 22.04, WSL2)

```bash
mkdir -p ~/tars_med_ws && cd ~/tars_med_ws
git clone https://github.com/ESME-ADOPT-AI-HACKATHON/thomas.git .
mkdir -p src && cd src
git clone https://github.com/ESME-ADOPT-AI-HACKATHON/PC-simu.git     # plateau
git clone --depth 1 https://github.com/unitreerobotics/unitree_ros.git
touch unitree_ros/COLCON_IGNORE
# seulement pour l'ancienne scène G1 à jambes (scene_medicale.xml) :
# maillages du G1 : clone partiel de mujoco_menagerie (~56 Mo)
git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git
git -C mujoco_menagerie sparse-checkout set unitree_g1
bash ~/tars_med_ws/scene/installer_assets.sh
pip3 install "mujoco==3.2.6" "numpy<2.0"
```

## Utilisation

```bash
# robot G1-D + Dex1-1 (régénérer seulement si le script change)
python3 ~/tars_med_ws/models/build_g1_dex1.py
python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/models/g1_dex1.xml

# objets + sangles : génère dans scene/ la scène G1-D (scene_g1d_medicale.xml)
# et l'ancienne scène PC-simu (scene_medicale.xml), puis vérifie
python3 ~/tars_med_ws/objets/objets_medicaux.py
python3 ~/tars_med_ws/objets/voir_objets.py          # bilan + images dans debug/
python3 ~/tars_med_ws/objets/voir_objets.py --vue    # viewer

# scène complète G1-D : base mobile + plateau + objets + sangles
python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/scene/scene_g1d_medicale.xml

# action « tenir la poche de perfusion » (viewer) ; --depart alea pour un départ au hasard
python3 ~/tars_med_ws/remise/remise_poche.py
MUJOCO_GL=egl python3 ~/tars_med_ws/remise/remise_poche.py --sans-ecran --essais 15   # banc d'essai
python3 ~/tars_med_ws/remise/test_planif.py 40       # planificateur seul, 41 départs

# scène d'animation (pitch) : générer, voir, captures dans debug/animation_*.png
python3 ~/tars_med_ws/animation_mujoco/build_scene_animation.py
python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/animation_mujoco/scene_animation.xml
MUJOCO_GL=egl python3 ~/tars_med_ws/animation_mujoco/captures.py
# robot mobile : viewer, ou vidéo debug/animation_deplacement.mp4 (+ test de la pâte à modeler)
python3 ~/tars_med_ws/animation_mujoco/demo_deplacement.py
MUJOCO_GL=egl python3 ~/tars_med_ws/animation_mujoco/demo_deplacement.py --sans-ecran --test-arrachement

# (ancien) démo des sangles en temps réel
python3 ~/tars_med_ws/scene/demo_sangles.py
```

Ces commandes se tapent dans le terminal Ubuntu. Depuis PowerShell, les préfixer
par `wsl -d Ubuntu-22.04 --`.

Le dossier de scène se règle avec la variable `SCENE` (défaut `~/tars_med_ws/scene`).
