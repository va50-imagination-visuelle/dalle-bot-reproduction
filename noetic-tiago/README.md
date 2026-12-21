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
./start_tiago_simulation.sh
```

La simulation ouvre Gazebo et RViz. Le script place TIAGo devant une table et
positionne son bras au-dessus de celle-ci. La caméra RGB-D, la profondeur et les
nuages de points peuvent être visualisés dans RViz.

Pour envoyer une pose 3D à la pince avec MoveIt, consulter la
[procédure de commande cartésienne](docs/robotique/commande_pose_3d_moveit.md).

## Reproduire les trois déplacements en simulation

Dans le conteneur, depuis `/home/pal/ros_ws`, compiler et sourcer le workspace,
puis ouvrir Gazebo avec la base fixe utilisée pour l'expérience.

```bash
catkin_make -DCATKIN_ENABLE_TESTING=OFF -DDISABLE_PAL_FLAGS=ON
source /opt/pal/gallium/setup.bash
source devel/setup.bash --extend
./start_tiago_simulation.sh --fixed-base
```

Dans un deuxième terminal du conteneur, avec les mêmes environnements sourcés,
lancer la séquence avec une seule commande. L'option `--recorded-poses`
charge les cibles enregistrées et démarre automatiquement le publisher qui
actualise les poses initiales à partir de Gazebo.

```bash
rosrun va50_robot_control run_three_moves_gazebo.py --recorded-poses --execute
```

Avec un node de perception déjà actif, utiliser directement son topic
`ObjectMove3DArray` dans Gazebo.

```bash
rosrun va50_robot_control run_three_moves_gazebo.py --execute \
  --topic /perception_va50/poses_3d
```

La séquence déplace la fourchette par glissement tenu dans la pince, pousse
l'assiette jusqu'à la limite de collision, puis contourne l'assiette avec le
couteau par poussées mesurées avant sa prise et sa mise en place finale.
L'option `--fork-strategy lift` permet d'essayer la prise avec soulèvement.
Les poussées de l'assiette s'appuient sur les poses actualisées des objets,
avec une marge de sécurité et un espace réservé à la future prise du couteau.
En cas d'interruption, `--start-at plate` ou `--start-at knife` reprend la
séquence à partir de la scène mesurée.
La commande essaie automatiquement plusieurs prises et trajectoires en cas
d'échec récupérable et vérifie les poses acceptées avant d'annoncer le succès.
Le démarrage avec `--fixed-base` et le
publisher de simulation sont réservés aux essais Gazebo. Les poses réelles
demandent une perception actualisée avec le même format `ObjectMove3DArray`.

Lors de l'essai Gazebo du 20 décembre 2026, la séquence a été reprise aux
étapes interrompues dans la même scène. Les trois objets ont finalement été
déplacés et libérés, avec les mesures suivantes dans `base_footprint`.

| Objet | Déplacement net | Erreur XY sur cible corrigée | Erreur XY sur cible demandée |
|---|---:|---:|---:|
| Fourchette | 141,8 mm | 8,9 mm | 25,7 mm |
| Assiette | 94,4 mm | 0,6 mm | 106,4 mm |
| Couteau | 284,9 mm | 12,7 mm | 38,8 mm |

La pose finale de l'assiette est limitée par la position initiale du couteau
et l'espace réservé à sa manipulation. Le contrôle final confirme une base
immobile, trois objets stables sur la table, des empreintes disjointes avec
10 mm de marge et une pince ouverte sans objet attaché dans MoveIt.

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
