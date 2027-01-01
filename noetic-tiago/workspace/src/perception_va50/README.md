# Perception VA50

La perception est lancée par `roslaunch bringup_va50 va50.launch` dans Gazebo.
Les dépendances Python du modèle sont déclarées dans `requirements.txt`.
Voir le [guide principal](../../../README.md) pour les commandes de démarrage.

## Orientation de la fourchette et du couteau

Pour la fourchette et le couteau à manche rouge de la scène VA50, `perception_node.py` identifie les
pixels rouges à l'intérieur du masque YOLOE et utilise leur position pour
orienter l'axe principal. L'angle 2D est dirigé du manche rouge vers l'autre
extrémité (dents de la fourchette, pointe du couteau) : 0° pointe vers la droite de l'image et +90°
vers le bas. Il peut aller de -180° à +180°. Le format des messages est
inchangé, mais le sens de `angle_deg` pour `fork` et `knife` a changé.

Pour le couteau, ce sens n'est pas encore exploité par la manipulation :
`rearrange_knife_gazebo.py` choisit toujours la rotation la plus courte.

La méthode est une heuristique spécifique au manche rouge, pas un détecteur
générique de manches ni une garantie sur une image générée. Si la couleur ou
la position du rouge est ambiguë, l'ustensile est omis et un avertissement
ROS est émis. Vérifier visuellement les masques YOLOE et les angles avant tout
mouvement. Pour retrouver l'ancien axe non dirigé, définir le paramètre privé
`~direct_fork_angle` ou `~direct_knife_angle` à `false` avant de lancer le nœud.

Le message 3D existant ne contient aucun indicateur de confiance ou de
convention. Pour les poses produites avec la détection du manche activée,
lancer la planification de la prise dans Gazebo avec
`rosrun va50_robot_control pick_place_perception.py --directed-fork`.
Ce mode vise par défaut un point à 29 mm du centre vers le manche, vérifie le
sens initial avec la source d'observation et conserve celui de la pose cible. Ajouter `--execute` pour
exécuter le cycle en simulation. Réserver cette option aux nouvelles poses.
Le passage de l'angle image à une orientation métrique sur la table dépend
aussi de la calibration et de la perspective et reste à valider.

Vérifications locales sans YOLOE :

```bash
python3 -m unittest discover -s workspace/src/perception_va50/tests -v
```

Les tests utilisent des régions de fourchette et de couteau tracées à la main sur les deux
images fournies, et ne valident pas la qualité de la segmentation YOLOE.
