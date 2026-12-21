# Environnement Docker ROS Noetic pour TIAGo

Ce dossier contient l'environnement Docker ainsi que le workspace ROS
persistant du projet. Pour le guide complet, consulter le
[README principal](../README.md).

## Démarrage rapide

Depuis ce dossier :

```bash
./build.sh
./server.sh
./client.sh
```

Puis, dans le conteneur :

```bash
cd /home/pal/ros_ws
catkin_make -DCATKIN_ENABLE_TESTING=OFF -DDISABLE_PAL_FLAGS=ON
source /opt/pal/gallium/setup.bash
source devel/setup.bash --extend
./start_tiago_simulation.sh --fixed-base
```

La simulation ouvre Gazebo et RViz. Le script place TIAGo devant une table et
positionne son bras au-dessus de celle-ci. La caméra RGB-D, la profondeur et les
nuages de points peuvent être visualisés dans RViz.

## Pipeline complet avec perception

La simulation doit être démarrée dans un premier terminal avec
`./start_tiago_simulation.sh --fixed-base`. Dans un deuxième terminal du
conteneur, préparer les dépendances Python de la perception une première fois
pour l'image Docker utilisée.

```bash
cd /home/pal/ros_ws
python3 -m pip install --user -r src/perception_va50/requirements.txt
source /opt/pal/gallium/setup.bash
source devel/setup.bash --extend
```

L’image cible à utiliser se trouve dans `src/perception_va50/images/target.png`.
Le modèle YOLOE est fourni dans `src/perception_va50/models/`.

```bash
roslaunch bringup_va50 va50.launch execute:=true
```

Le lancement orchestre l'initialisation du robot, les quatre nœuds de perception,
la vérification des positions initiales par rapport à Gazebo, puis la séquence
robotique. La perception publie sur `/perception_va50/poses_3d`. Le pont
`perception_pick_place.py` republie les positions initiales actualisées depuis
Gazebo et conserve les cibles perçues. L'option `execute:=false` initialise
également le robot, puis vérifie la planification de la fourchette.

## Reproduire les trois déplacements avec les cibles enregistrées

Après le démarrage de Gazebo avec la base fixe, dans un autre terminal du
conteneur ayant sourcé les mêmes environnements, lancer

```bash
rosrun va50_robot_control run_three_moves_gazebo.py --recorded-poses --execute
```

Ce mode démarre le publisher des poses simulées automatiquement. Il reproduit
l'expérience robotique sans les dépendances YOLOE. Les étapes sont le glissement
contrôlé de la fourchette, la poussée de l'assiette jusqu'à la limite de
collision, le contournement de l'assiette puis le glissement final du couteau.

`--start-at plate` ou `--start-at knife` permet de reprendre une expérience
interrompue à partir de la scène mesurée. Le lanceur contrôle les objets et la
base, les marges de collision et les erreurs par rapport aux poses acceptées.

Le dernier essai complet avec cibles enregistrées (20 décembre 2026) a validé
les trois placements dans une seule exécution. Les erreurs sur les cibles
corrigées étaient de 14,8 mm pour la fourchette, 1,7 mm pour l'assiette et
13,7 mm pour le couteau. Voir l'[historique robotique](../docs/robotique/historique_developpement_robotique.md).

La méthode de manipulation et le pont de perception utilisent les poses des
modèles Gazebo. La chaîne complète avec YOLOE reste à valider dans cet
environnement et la manipulation sur le TIAGo physique nécessite une source
réelle de positions actualisées.

## Persistance

Les montages utilisés par `server.sh` sont :

| Dossier local | Chemin dans le conteneur |
|---|---|
| `ros` | `/home/pal/.ros` |
| `workspace` | `/home/pal/ros_ws` |
| `share` | `/home/pal/share` |

Développer les packages ROS dans `workspace/src`. Les dossiers `build`,
`devel`, `install` et les logs sont générés localement et ignorés par Git.

## Conteneur et SSH

- Image : `epan/tiago:noetic`
- Conteneur : `epan-tiago-noetic-ssh`
- Port SSH : `2222`
- Utilisateur : `pal`

`client.sh` utilise directement `docker exec` ; une clé SSH n'est donc pas
requise pour ouvrir un terminal avec ce script.

## Captures

<img src="./images/gazebo.jpg" alt="Simulation TIAGo dans Gazebo" width="500"/>
<img src="./images/rviz.jpg" alt="Visualisation TIAGo dans RViz" width="500"/>

## Documentation TIAGo

Consulter le [manuel TIAGo](https://docs.pal-robotics.com/tiago-single/handbook.html)
pour les topics, contrôleurs et interfaces du robot.
