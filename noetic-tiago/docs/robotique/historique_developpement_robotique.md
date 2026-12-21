# Historique du développement robotique

## Objet du document

Ce document rassemble le cheminement de la partie robotique du projet, depuis les premières commandes de pose jusqu'à l'exécution automatique des déplacements de la fourchette, de l'assiette et du couteau dans Gazebo. Il distingue les essais effectués, les problèmes rencontrés et les corrections intégrées. Les résultats d'une simulation ne constituent pas une validation sur le TIAGo réel.

## Point de départ

La partie robotique devait consommer les poses produites par la perception et déplacer les objets avec TIAGo et MoveIt. Le message retenu est `ObjectMove3DArray`. Chaque mouvement fournit un label, une pose initiale et une pose cible. Les poses destinées au robot sont exprimées en mètres, en quaternions et dans `base_footprint`.

Pour avancer sans attendre la chaîne de perception, un publisher Gazebo a d'abord fourni des poses d'essai. Ensuite, le script `publish_simulated_scene_poses.py` a publié les cibles enregistrées du projet et relu périodiquement les poses initiales de Gazebo. Cela permettait de réutiliser les scripts de manipulation avec une scène mesurée.

## Commande cartésienne et modèle de scène

Les premiers essais ont établi la chaîne de commande MoveIt, vérifié l'atteignabilité des poses et ajouté les objets de la table comme obstacles de collision. Les poses étaient contrôlées dans le repère du robot, puis exécutées par trajectoires cartésiennes surveillées.

La posture du robot a été fixée à partir des réglages observés dans Gazebo et des captures de la posture de référence. Une option de base fixe a été ajoutée au monde de simulation afin de rendre les comparaisons de déplacements répétables. Les scripts contrôlent la dérive de la base pendant les poussées.

Les modèles de fourchette, de couteau et d'assiette, ainsi que la géométrie des doigts, ont nécessité des ajustements. Les objets devaient reposer à la bonne hauteur, être visibles par Gazebo et avoir des boîtes de collision cohérentes avec leur forme. Un autre problème venait du chargement d'un monde Gazebo différent de celui du projet. Les chemins de ressources et de modèles ont été ajustés au lancement.

## Fourchette

### Première approche par prise et soulèvement

La première méthode consistait à saisir la fourchette près de son centre physique, à contrôler la prise, puis à la déplacer vers la pose cible. Le centre facilite la symétrie des doigts, mais ne garantit pas une bonne prise. La fourchette est longue et étroite, donc les surfaces de contact et l'orientation de son axe comptent aussi.

Les premiers essais ont montré que MoveIt pouvait atteindre la pose de la pince sans assurer que la fourchette restait saisie. Le contrôle a donc comparé la pose de l'objet à sa pose relative dans la pince pendant le soulèvement et le transfert. En cas de glissement, le mouvement devait s'arrêter avant la dépose.

### Passage au glissement soutenu

Le soulèvement a produit des prises instables ou des transferts refusés par MoveIt. La solution testée ensuite a été de garder la fourchette en contact avec la table et de la faire glisser sous une pince fermée. Chaque petit déplacement met à jour la pose de la fourchette, l'attachement de collision dans MoveIt et le chemin restant.

Les essais ont rencontré une dérive verticale des doigts, une perte de contact et parfois un objet qui se soulevait ou se déplaçait hors du repère de la pince. La commande de glissement a été modifiée pour maintenir une orientation verticale et une hauteur de doigt calculée par rapport à la table. Les segments avec de grands sauts articulaires sont rejetés. Une perte de stabilité interrompt le segment, attend que l'objet se stabilise et recalcule le suivant.

La libération a également posé problème. Une pince trop basse peut coincer un doigt contre la table, ce qui empêche son ouverture et peut pousser l'objet. La solution actuelle consiste à relever les doigts verticalement sous surveillance avant de les ouvrir.

## Assiette et limite avant collision

L'assiette n'est pas pincée ni soulevée dans la méthode actuelle. Le robot la pousse par le bord avec les doigts fermés. Une poussée planifiée est limitée à une fraction courte de la trajectoire, puis la pose mesurée de l'assiette et des objets voisins est relue.

La cible demandée peut être inaccessible parce que le couteau ou la fourchette occupe l'espace nécessaire. Le code calcule alors l'endroit où l'empreinte de l'assiette rencontrerait un obstacle, conserve une marge et arrête la poussée avant cette collision. Dans la séquence, un espace est réservé autour du couteau pour laisser la place à sa manipulation ultérieure.

Une première poussée a déplacé l'assiette d'environ 3,9 cm. Une autre a été interrompue parce que la fourchette avait bougé d'environ 5 mm. Le robot s'est arrêté, a relevé la pince et a recalculé le chemin à partir de la scène actualisée. Les boîtes de collision des voisins ont ensuite reçu une marge supplémentaire pour réduire les contacts accidentels.

## Couteau et contournement de l'assiette

La cible du couteau se trouvait de l'autre côté de l'assiette. Une trajectoire directe de la pince pouvait entrer en collision, et une approche de prise par le dessus manquait parfois de portée ou de chemin cartésien complet.

Une méthode par poussées mesurées a été élaborée. Le robot aligne d'abord le couteau dans un passage latéral, le pousse dans son axe le long de l'assiette, puis le rapproche du centre accessible au bras. Les poussées sont courtes, vérifient l'empreinte balayée et relisent les positions du couteau, de la fourchette et de l'assiette. Certaines poussées de rotation utilisent un contact décentré, puis la pince est relevée et la trajectoire recalculée.

Les difficultés rencontrées ont inclus une marge de collision trop stricte alors que le couteau était déjà proche de la fourchette, une hauteur insuffisante des doigts, des descentes incomplètes, un couteau qui dépassait du bord et une libération bloquée contre la table. Les corrections comprennent une séparation géométrique mesurée, une reprise depuis l'objet réellement observé, une ouverture plus étroite près de l'assiette, et le relèvement des doigts avant ouverture.

La pose finale du couteau est acceptée avec une tolérance de 20 mm. La cible de la dernière prise peut être ajustée localement pour obtenir une pose accessible et sans collision. L'erreur rapportée par le script est calculée par rapport à cette cible corrigée. Le lanceur conserve aussi les cibles acceptées pour vérifier les résultats.

## Enchaînement automatique

Le script `run_three_moves_gazebo.py` enchaîne maintenant les étapes suivantes.

1. Lire les poses publiées dans un `ObjectMove3DArray`.
2. Saisir et faire glisser la fourchette en vérifiant les obstacles.
3. Pousser l'assiette jusqu'à sa cible libre la plus proche.
4. Contourner l'assiette avec le couteau, puis le placer.
5. Vérifier les poses finales, l'absence d'objet attaché, la stabilité des objets, la base immobile et les marges entre objets.

Les échecs récupérables peuvent déclencher une nouvelle prise ou une reprise basée sur les poses mesurées. Le lanceur peut démarrer son publisher de simulation avec `--recorded-poses`, ce qui permet de lancer un essai Gazebo en une seule commande.

```bash
rosrun va50_robot_control run_three_moves_gazebo.py --recorded-poses --execute
```

Avec un publisher de perception déjà actif, le même lanceur reçoit son topic.

```bash
rosrun va50_robot_control run_three_moves_gazebo.py --execute \
  --topic /perception_va50/poses_3d
```

La première validation du lanceur en une commande a réussi pour la fourchette et l'assiette, mais a échoué sur un passage du couteau trop proche de la fourchette. Une reprise complète ultérieure a réussi depuis une simulation redémarrée, sans modifier les scripts pendant l'exécution. Cet essai a utilisé des reprises automatiques au cours du glissement du couteau.

## Résultats de l'essai complet réussi

Lors de l'essai de référence du 21 décembre 2026, la simulation Gazebo a été redémarrée et les objets sont partis de leurs poses initiales enregistrées. La commande unique a déplacé les trois objets et le contrôle final a vérifié deux fois la scène.

| Objet | Déplacement net | Erreur sur cible acceptée |
|---|---:|---:|
| Fourchette | 114,8 mm | 14,8 mm |
| Assiette | 93,5 mm | 1,7 mm |
| Couteau | 292,0 mm | 13,7 mm |

La base est restée immobile. Les objets étaient stables sur la table, les empreintes n'étaient pas en collision selon la marge configurée et aucun objet ne restait attaché dans MoveIt. Le message final du lanceur était `Sequence succeeded: all requested placements verified.`

Ces valeurs caractérisent une exécution réussie de la simulation et les tolérances du code. Elles ne démontrent pas à elles seules la répétabilité statistique ni le fonctionnement sur le robot physique.

## Difficultés transversales et solutions essayées

| Difficulté | Approche essayée ou correction intégrée |
|---|---|
| Pose atteinte mais prise absente | Vérifier les poses mesurées et interrompre au glissement. |
| Transfert de la fourchette instable | Essayer la prise avec soulèvement, puis préférer un glissement tenu et surveillé. |
| Objet voisin déplacé légèrement | Arrêter, relire la scène, augmenter la marge de collision et replanifier. |
| Cible d'assiette occupée | Calculer une limite libre sur la ligne de poussée et réévaluer après chaque poussée. |
| Couteau derrière l'assiette | Le faire passer par un couloir latéral avec des poussées mesurées. |
| Chemin cartésien incomplet | Recalculer depuis la pose mesurée et essayer d'autres prises ou orientations. |
| Pince bloquée à la libération | Relever les doigts verticalement avant l'ouverture. |
| Reprise utilisant une vieille boîte de collision | Retirer provisoirement la boîte de l'objet déplacé pour vérifier les poses candidates, puis remettre sa géométrie mesurée avant l'exécution. |
| Plusieurs commandes manuelles nécessaires | Ajouter les reprises et vérifications à un lanceur unique, ainsi qu'un publisher de poses simulées optionnel. |

## Fichiers principaux

- `pick_place_perception.py` contient la prise, le suivi du glissement, le contrôle d'obstacles et la libération.
- `push_plate_gazebo.py` calcule et exécute les poussées de l'assiette.
- `push_knife_gazebo.py` exécute une poussée mesurée du couteau.
- `rearrange_knife_gazebo.py` organise son contournement de l'assiette et sa pose finale.
- `run_three_moves_gazebo.py` lance la séquence, ses reprises et les vérifications finales.
- `publish_simulated_scene_poses.py` publie les cibles enregistrées et les poses initiales observées dans Gazebo.
- `plan_fork_pregrasp.py` et `plan_plate_rim_grasp.py` contiennent les utilitaires de pose, de pince et de géométrie.

## État actuel et suite logique

La partie robotique dispose d'une séquence Gazebo complète et validée une fois depuis l'état initial, par commande unique. L'exécution inclut des arrêts contrôlés et des reprises quand un mouvement partiel ou une perte de contact survient.

La suite consiste à répéter plusieurs fois le même essai depuis un état initial restauré pour mesurer sa reproductibilité, puis à utiliser les poses actualisées de la vraie perception. Les paramètres de géométrie, de contact, de friction et de tolérance établis dans Gazebo devront être confrontés aux mesures du robot réel avant d'y lancer la séquence.
