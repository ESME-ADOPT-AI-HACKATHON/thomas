# Projet T.A.R.S.-Med — hackathon (3 jours)

## Contexte
Robot médical assistant : sur commande vocale, le robot prend un objet médical
posé sur un plateau fixé à lui et le tend au chirurgien.
Mon périmètre : UNIQUEMENT la manipulation (saisie + remise).
La vision et la reconnaissance vocale sont faites par d'autres équipes.

## Robot réel
- Unitree G1-D : buste G1 (2 bras 7 DDL) sur base roulante. Il NE MARCHE PAS.
- Effecteurs : 2 pinces Unitree Dex1-1 (2 doigts parallèles, 1 seul DDL,
  course 90 mm, mors 80 mm, force réglable 5–120 N).

## Stack
- WSL2, Ubuntu 22.04, ROS 2 Humble (sourcé dans ~/.bashrc, ROS_DOMAIN_ID=17), Python 3.10
- MuJoCo 3.2.6 avec numpy<2.0 (ne pas changer ces versions)
- Workspace : ~/tars_med_ws ; dépôt équipe dans src/tars_med
  (projet_interfaces = messages/actions, tars_med_sim = nœuds MuJoCo)
- Interfaces ROS 2 : /joint_states, /perception/object_pose,
  action /manipulation/execute_grasp (projet_interfaces/action/ExecuteGrasp)
- Dépôts Unitree de référence dans src/ (ignorés par colcon via COLCON_IGNORE) :
  unitree_mujoco (figé au commit 1eb6642e), unitree_ros, xr_teleoperate

## Choix techniques
- Simulation : torse FIXE (pas de freejoint ; le G1-D n'a pas de jambes ; base, roues,
  colonne de levage et rotation du buste figées ; aucun équilibre à gérer).
- Modèle du robot : ~/tars_med_ws/models/g1_dex1.xml, GÉNÉRÉ par models/build_g1_dex1.py
  depuis src/unitree_ros/robots/g1_d_description/g1_d_with_dex1_1.urdf (ne pas l'éditer
  à la main : modifier le script et le relancer).
- Pince en simulation : actionneurs left_gripper / right_gripper, consigne = écart/2
  (0 = fermée, 0.041 = ouverte 82 mm) ; serrer = consigne -0.03, la force de serrage
  est alors actuator_forcerange (5–120 N).
- Manipulation CODÉE EN DUR : les objets ont des emplacements fixes sur le plateau.
  Pour chaque objet, une séquence de poses articulaires :
  pre_saisie -> saisie -> fermeture -> levee -> remise.
- Plateau et objets : dépôt équipe src/PC-simu (github ESME-ADOPT-AI-HACKATHON/PC-simu).
  Plateau à 9 cases (plateau.xml, cases.json), fixé au torse ; 1 objet par case :
  1 seringue, 2 gaz, 3 gants, 4 pansement_compressif, 5 pansement_thoracique,
  6 aiguille_decomp, 7 pince_stylo, 8 rouleau, 9 ciseaux.
  Chaque objet doit tenir dans sa case ET dans cases.json["ouverture_max"] de la pince.
- PC-simu utilise un G1 29 DDL (mujoco_menagerie, lien `assets` à créer) + Dex1-1,
  et MuJoCo 3.3.7 ; son build_scene.py régénère objets.xml (cylindres de test).
- MON dépôt git = ~/tars_med_ws -> github ESME-ADOPT-AI-HACKATHON/thomas (branche main).
  src/ est ignoré (chaque dépôt y a son propre git). Ne jamais pousser dans PC-simu.
- On ne modifie JAMAIS PC-simu : ses fichiers de scène (g1_tars.xml, plateau.xml,
  ceinture.xml, objets.xml, scene_tars.xml, cases.json, config.py, meshes_dex1/) sont
  COPIÉS dans ~/tars_med_ws/scene (commit source dans scene/SOURCE_PC-SIMU.txt).
  Maillages G1 : clone partiel src/mujoco_menagerie (sparse unitree_g1) +
  scene/installer_assets.sh -> scene/assets (non versionné).
- ROBOT CIBLE = G1-D sur BASE MOBILE (consigne de l'utilisateur, 2026-12-03 : « il faut
  rester sur le G1 avec la base mobile »). SCÈNE PRINCIPALE = scene/scene_g1d_medicale.xml,
  GÉNÉRÉE par scene/build_scene_g1d.py (appelé par objets_medicaux.py) : models/g1_dex1.xml
  + plateau.xml et ceinture.xml fixés sur torso_link (même repère torse que PC-simu,
  ceinture en (-0.141, 0, -0.029)) + sangles + objets décalés de (torse G1-D − torse
  PC-simu) ; keyframe "repos" (bras 0.2/±0.2/0/1.28, pinces ouvertes 0.041).
  Actionneurs G1-D : left_shoulder_pitch, …, left_gripper (sans suffixe _joint).
  scene_medicale.xml (G1 à jambes PC-simu) = gardée pour compatibilité seulement.
- MON travail sur les objets : ~/tars_med_ws/objets/objets_medicaux.py (définitions en
  primitives) génère objets_medicaux.xml, g1_tars_medical.xml, scene_medicale.xml DANS
  scene/ (variable SCENE) ; objets/voir_objets.py = vérif sans robot.
- Sangles (scene/sangles.py, insérées dans g1_tars_medical.xml) : plateau porté comme
  un plateau de vendeur de beignets. De chaque côté, plaque triangulaire fixe (4 mm,
  orange translucide) sur torso_link : A = haut de l'épaule côté cou (0.03, ±0.07, 0.30),
  B = coin avant extérieur, C = coin arrière extérieur du plateau (haut du rebord).
  Interdit au bras de passer SOUS la sangle ; libre au-dessus/sur le côté ; aucun contact
  au repos. Contact exclu avec shoulder_pitch/roll. Obstacle physique seulement (l'IK
  de l'équipe ne le connaît pas).
- Objets modélisés : seringue (case 1, à plat, cotes du plan : poussoir Ø20x16,
  collerette 36x2, corps Ø22x94, embout Ø10x36, 15 g) ;
  compresse = "gaz" (cylindre Ø30x70 couché, 10 g), DÉPLACÉE le 2026-12-03 dans la
  case 6 (case centrale, derrière le rouleau, à côté de la Micropore ; champ case=6 de
  COMPRESSE), axe selon x (profondeur 100 mm), jeu 14,5 mm ; case 2 vide. Le corps
  garde le nom "gaz" (cases.json dit encore case 6 = aiguille_decomp : à signaler à
  l'équipe). OBJET MOU déjà mesuré pincé : à la saisie, ne pas fermer sous 30 mm, force
  faible (~10 N) ; frottement de roulement fort (condim 6) pour qu'il ne roule pas ;
  rouleau de sparadrap (case 8, tube Ø35/Ø25 x 25 mm, 12 g) en anneau de 24 boîtes
  (trou réellement vide), posé À PLAT sur une face (choix équipe, ROULEAU_POSE="debout").
  Prise délicate : Ø35 > ouverture_max 33 mm de la case 8 -> prendre la paroi
  (un mors dans le trou) ou serrer le haut du rouleau (entre 20 et 25 mm de haut).
  ciseaux (case 9, à plat, 152 x 65 mm, 45 g) : anneaux en capsules (épaisseur 10 mm),
  lame unique en 3 boîtes effilées (épaisseur 3 mm, acier), prise prévue sur le corps
  plastique près du pivot. Plus grands que la case (95 x 140) : posés EN BIAIS, angle
  cherché par placer_dans_case() -> 122,25°, retournés, jeu 0,6 mm seulement.
  case 5 : le pansement thoracique (trop plat à saisir) est REMPLACÉ par une boîte
  3M Micropore 87 x 58 x 34 mm, 55 g, à plat, coins arrondis r 6 mm (2 boîtes + 4
  cylindres) ; corps toujours nommé "pansement_thoracique" (cases.json, keyframe).
  Prise : serrer les 58 mm (<= ouverture_max 65), au-dessus des cloisons (dépasse de 14 mm).
- Boîte de Doliprane (2026-12-03) : pavé jaune 76 x 42 x 19 mm, 20 g, à plat, corps
  "doliprane" (nouveau, absent de cases.json), en case 7 (devant la seringue), 76 mm
  selon y, jeu 15,5 mm ; ne dépasse pas des cloisons (20 mm) -> mors à descendre dans la case.
- Pack de 8 unidoses de sérum physiologique (2026-12-03) : corps "serum_phy" (absent de
  cases.json), case 4 (grande case derrière les ciseaux, ex-pansement_compressif), un seul
  corps rigide 4 x 2 = 58 x 24 x 80 mm, 50 g ; unidose = corps 14,5 x 12 x 57 + épaule en
  3 marches + col + bouchon 11 x 7 x 11. COUCHÉ À PLAT (SERUM_POSE="a_plat", demande
  utilisateur) : face 58 x 80 au sol, 24 mm de haut, bouchons vers l'avant (+x), jeu 40 mm.
  Ne dépasse des cloisons que de 4 mm -> mors à descendre dans la case, serrer les 58 mm
  au milieu des corps. (SERUM_POSE="debout" : 80 mm de haut, serrer les 24 mm.)
- Repère de l'utilisateur pour « au-dessus / en dessous » : vue de dessus AVANT du
  plateau EN HAUT (droite de l'image = droite du robot). Ex. case 6 « sous le rouleau »,
  case 7 « au-dessus de la seringue ». (debug/objets_medicaux.png est dans l'autre sens.)
- Cases 2, 3 = VIDES dans la scène (3 : objet plat pas encore modélisé ; 4 : sérum phy ;
  2 : la compresse est partie en case 6)
  (demande utilisateur 2026-12-03 : seulement les objets modélisés). Les cylindres de test
  de PC-simu sont filtrés par GARDER_CYLINDRES_TEST = False dans objets_medicaux.py.
- Réutiliser au maximum les ressources Unitree existantes plutôt que tout refaire.

## Façon de travailler
- Rendu headless possible : MUJOCO_GL=egl. Sauvegarder des PNG dans debug/
  aux étapes clés pour vérifier visuellement.
- Avancer par petites étapes testables, lancer le code et vérifier
  avant de passer à la suite.
- Ne jamais modifier src/unitree_mujoco (dépôt figé) : copier ce dont on a besoin.
- Priorité : une démo qui marche > une solution élégante.
