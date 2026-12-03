# T.A.R.S.-Med — manipulation (Thomas)

Workspace de la partie manipulation du robot médical T.A.R.S.-Med
(hackathon ESME Adopt AI). Contexte, choix techniques et règles : voir `CLAUDE.md`.

## Contenu

| Dossier | Rôle |
| --- | --- |
| `models/` | `g1_dex1.xml` : Unitree G1-D + 2 pinces Dex1-1 en MJCF, torse fixe. Généré par `build_g1_dex1.py` depuis l'URDF officiel `unitree_ros`. `meshes/` : maillages Unitree. |
| `scene/` | Scène complète (G1 + Dex1-1 + plateau + objets + sangles). Fichiers de base COPIÉS de PC-simu (voir `SOURCE_PC-SIMU.txt`) pour ne jamais modifier ce dépôt. `sangles.py` : triangles des sangles. `installer_assets.sh` : prépare `scene/assets` (non versionné). |
| `objets/` | Objets médicaux du plateau en primitives MuJoCo (`objets_medicaux.py`, écrit dans `scene/`) et vérification sans robot (`voir_objets.py`). |
| `debug/` | Images de contrôle. |

Objets modélisés : seringue (case 1), compresse (case 2), boîte 3M Micropore
(case 5, à la place du pansement thoracique), rouleau de sparadrap (case 8),
ciseaux (case 9). Les autres cases gardent les cylindres de test.

Sangles : le plateau est porté par deux sangles (haut de l'épaule -> coin avant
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

# objets + sangles : génère objets_medicaux.xml, g1_tars_medical.xml,
# scene_medicale.xml dans scene/, puis vérifie
python3 ~/tars_med_ws/objets/objets_medicaux.py
python3 ~/tars_med_ws/objets/voir_objets.py          # bilan + images dans debug/
python3 ~/tars_med_ws/objets/voir_objets.py --vue    # viewer

# scène complète : robot + plateau + objets + sangles
python3 -m mujoco.viewer --mjcf=$HOME/tars_med_ws/scene/scene_medicale.xml
```

Le dossier de scène se règle avec la variable `SCENE` (défaut `~/tars_med_ws/scene`).
