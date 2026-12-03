#!/bin/bash
# Prépare scene/assets : maillages du G1 (mujoco_menagerie) + pinces Dex1-1.
# Équivalent du lien "assets" du README de PC-simu, mais dans le dépôt thomas,
# sans toucher à PC-simu. À relancer après un nouveau clone. scene/assets n'est pas versionné.
#
# Pré-requis (clone partiel, ~56 Mo au lieu de >1 Go) :
#   cd ~/tars_med_ws/src
#   git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git
#   git -C mujoco_menagerie sparse-checkout set unitree_g1
set -e
ICI="$(cd "$(dirname "$0")" && pwd)"
MENAGERIE="${MENAGERIE:-$HOME/tars_med_ws/src/mujoco_menagerie}"
[ -d "$MENAGERIE/unitree_g1/assets" ] || { echo "manque $MENAGERIE/unitree_g1/assets (voir l'en-tête)"; exit 1; }
rm -rf "$ICI/assets"
mkdir -p "$ICI/assets"
ln -s "$MENAGERIE"/unitree_g1/assets/* "$ICI/assets/"     # liens vers les maillages du G1
cp "$ICI"/meshes_dex1/* "$ICI/assets/"                    # maillages de la pince (fichiers réels)
echo "scene/assets prêt : $(ls "$ICI/assets" | wc -l) fichiers"
